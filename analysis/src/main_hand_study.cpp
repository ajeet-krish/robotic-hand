// CrucibleFEA humanoid dexterous hand multi-pose study driver.
// Loads merged Tet10 assembly meshes built from the locked CAD STEP exports,
// assigns locked BOM materials, builds pin-to-bore and locked actuator/CMC ties,
// applies wrist constraints and load cases, and writes JSON + binary fields.
#include "fea.hpp"
#include "gmsh_io.hpp"
#include "loads_3d.hpp"
#include "postprocess.hpp"
#include "dynamics.hpp"
#include "json.hpp"
#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace fs = std::filesystem;

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
    Vec3() = default;
    Vec3(double xx, double yy, double zz) : x(xx), y(yy), z(zz) {}
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    double norm() const { return std::sqrt(x * x + y * y + z * z); }
};

static void put_vec(json::Value& obj, const std::string& key, const Vec3& v, double scale = 1.0) {
    json::Value a = json::Value::array();
    a.push(json::Value::number(v.x * scale));
    a.push(json::Value::number(v.y * scale));
    a.push(json::Value::number(v.z * scale));
    obj.set(key, a);
}

static Vec3 to_vec(const Node& n) { return {n.x, n.y, n.z}; }
static Node to_node(const Vec3& v) { return {v.x, v.y, v.z}; }

// Evaluate T10 element extrapolation weights at a physical point p.
// Because T10 shape functions reproduce linear geometry and linear fields,
// the 10 weights satisfy sum w_i = 1 and sum w_i x_i = p exactly.  The
// resulting tie constraint u_slave = sum w_i u_master_i is therefore exactly
// objective under rigid translations and rotations and has zero net internal
// force and moment.
static bool compute_extrap_weights(const Mesh& m, int elem, const Vec3& p,
                                   std::array<double, 10>& weights) {
    const auto& el = m.tet10_elements[elem];
    std::array<Node, 10> en;
    for (int k = 0; k < 10; ++k) en[k] = m.nodes[el[k]];
    // initial parent coordinates from the four corner nodes (straight T10)
    Vec3 p0 = to_vec(en[0]);
    Vec3 c1 = to_vec(en[1]) - p0;
    Vec3 c2 = to_vec(en[2]) - p0;
    Vec3 c3 = to_vec(en[3]) - p0;
    Vec3 rhs = p - p0;
    auto det3 = [](const Vec3& a, const Vec3& b, const Vec3& c) {
        return a.dot(b.cross(c));
    };
    double det = det3(c1, c2, c3);
    if (std::abs(det) < 1e-24) return false;
    double r = det3(rhs, c2, c3) / det;
    double s = det3(c1, rhs, c3) / det;
    double t = det3(c1, c2, rhs) / det;
    // Newton refinement using full 10-node geometry (handles curved midnodes)
    for (int it = 0; it < 8; ++it) {
        std::array<double, 10> N{};
        elements::T10Element::shape_funcs(r, s, t, N);
        Vec3 X{0, 0, 0};
        for (int k = 0; k < 10; ++k) X += to_vec(en[k]) * N[k];
        Vec3 res = p - X;
        if (res.norm() < 1e-12) break;
        auto dN = elements::T10Element::shape_derivs(r, s, t);
        Vec3 Ar{0, 0, 0}, As{0, 0, 0}, At{0, 0, 0};
        for (int k = 0; k < 10; ++k) {
            Vec3 pk = to_vec(en[k]);
            Ar += pk * dN[k][0];
            As += pk * dN[k][1];
            At += pk * dN[k][2];
        }
        double jd = det3(Ar, As, At);
        if (std::abs(jd) < 1e-24) break;
        double dr = det3(res, As, At) / jd;
        double ds = det3(Ar, res, At) / jd;
        double dt = det3(Ar, As, res) / jd;
        r += dr; s += ds; t += dt;
        if (std::abs(dr) + std::abs(ds) + std::abs(dt) < 1e-12) break;
    }
    std::array<double, 10> N{};
    elements::T10Element::shape_funcs(r, s, t, N);
    double sumN = 0.0;
    Vec3 Xcheck{0, 0, 0};
    for (int k = 0; k < 10; ++k) {
        sumN += N[k];
        Xcheck += to_vec(en[k]) * N[k];
        weights[k] = N[k];
    }
    if (std::abs(sumN - 1.0) > 1e-8 || (Xcheck - p).norm() > 1e-8) return false;
    return true;
}

struct Comp {
    std::string name;
    int id = -1;
    std::vector<int> elems;
    std::vector<int> nodes;
    std::vector<int> corner_nodes;
    bool is_pin = false;
    bool is_pad = false;
    bool is_steel = false;
    double mesh_volume_m3 = 0.0;
    double cad_volume_m3 = 0.0;
    double rho_eff = 0.0;
    double E = 0.0;
    double nu = 0.0;
    double Sy = 0.0;
    int material_id = 0;
    Vec3 center_m;
};

struct Pad {
    std::string name;
    std::string distal;
    Vec3 pad_center_m;
    Vec3 outer_center_m;
    Vec3 inner_center_m;
    Vec3 normal;
    Vec3 u_axis;
    Vec3 v_axis;
    double area_m2 = 0.0;
    double ext_u_m = 0.0;
    double ext_v_m = 0.0;
    double thickness_m = 0.0;
    double mass_kg = 0.0;
};

struct Face {
    std::array<int, 6> n{};
    Vec3 centroid;
    Vec3 normal;
    Vec3 bmin;
    Vec3 bmax;
    double area = 0.0;
    int comp = -1;
    int owner = -1;
};

struct TieMeta {
    int slave_node = -1;
    int slave_comp = -1;
    int master_comp = -1;
    int kind = 0;  // 0 pin-bore, 1 locked coupling
    double k = 0.0;
};

struct ProjResult {
    bool ok = false;
    double dist = 1e30;
    Vec3 point;
    double weights[6] = {0, 0, 0, 0, 0, 0};
    std::array<double, 10> w10{};
    double wmax = 0.0;
};

// Rank-1 rotational-objective directional penalty tie:
// energy 0.5 k (dir . (u_slave - sum_i w_i u_master_i))^2.
struct DirTie {
    int slave_node = -1;
    int slave_comp = -1;
    int master_comp = -1;
    int kind = 0;  // 0 pin radial, 1 pin axial, 2 pin spin stabilizer
    std::array<int, 10> master_nodes{};
    std::array<double, 10> weights{};
    Vec3 dir;
    double k = 0.0;
};

static void add_dir_tie_matrix(COOMatrix& K, const Mesh& m, const DirTie& dt) {
    std::vector<std::pair<int, double>> coef;
    coef.reserve(21);
    for (int c = 0; c < 3; ++c) {
        double dc = (c == 0) ? dt.dir.x : (c == 1) ? dt.dir.y : dt.dir.z;
        coef.push_back({m.dof_index(dt.slave_node, c), dc});
    }
    for (int i = 0; i < 10; ++i) {
        int mn = dt.master_nodes[i];
        double w = dt.weights[i];
        if (w == 0.0 || mn < 0) continue;
        for (int c = 0; c < 3; ++c) {
            double dc = (c == 0) ? dt.dir.x : (c == 1) ? dt.dir.y : dt.dir.z;
            coef.push_back({m.dof_index(mn, c), -w * dc});
        }
    }
    for (const auto& a : coef) {
        if (std::abs(a.second) < 1e-18) continue;
        for (const auto& b : coef) {
            if (std::abs(b.second) < 1e-18) continue;
            K.add(a.first, b.first, dt.k * a.second * b.second);
        }
    }
}

static void add_all_dir_ties_matrix(COOMatrix& K, const Mesh& m,
                                    const std::vector<DirTie>& dir_ties) {
    for (const auto& dt : dir_ties) add_dir_tie_matrix(K, m, dt);
}

struct AppliedResult {
    Vec3 force;
    Vec3 moment;
    double area = 0.0;
    int faces = 0;
};

static double get_number(const json::Value& v, const std::string& key) {
    return v.at(key).as_double();
}

static Vec3 get_vec(const json::Value& v) {
    const auto& a = v.items();
    return {a.at(0).as_double(), a.at(1).as_double(), a.at(2).as_double()};
}

static Vec3 node_pos(const Mesh& m, int i) { return to_vec(m.nodes[i]); }

// ------------------------- T6 face evaluation -------------------------
static void eval_t6(const Mesh& m, const std::array<int, 6>& f, double u, double v,
                    double N[6], Vec3& pos, Vec3& normal, double& jac) {
    double dNdu[6], dNdv[6];
    loads_3d::T6Face::shape_funcs(u, v, N);
    loads_3d::T6Face::shape_derivs(u, v, dNdu, dNdv);
    Vec3 tu{0, 0, 0}, tv{0, 0, 0};
    pos = {0, 0, 0};
    for (int i = 0; i < 6; ++i) {
        Vec3 p = to_vec(m.nodes[f[i]]);
        pos += p * N[i];
        tu += p * dNdu[i];
        tv += p * dNdv[i];
    }
    Vec3 c = tu.cross(tv);
    jac = c.norm();
    normal = (jac > 1e-18) ? c / jac : Vec3{0, 0, 0};
}

static int local_mid(int a, int b) {
    if (a > b) std::swap(a, b);
    if (a == 0 && b == 1) return 4;
    if (a == 1 && b == 2) return 5;
    if (a == 0 && b == 2) return 6;
    if (a == 0 && b == 3) return 7;
    if (a == 1 && b == 3) return 8;
    if (a == 2 && b == 3) return 9;
    return -1;
}

struct FaceTemp {
    int count = 0;
    int owner = -1;
    int a = 0, b = 0, c = 0;
};

static std::vector<Face> build_boundary_faces(const Mesh& m,
                                              const std::vector<int>& elem_comp,
                                              std::vector<std::vector<int>>& comp_faces) {
    const int face_def[4][3] = {{0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}};
    std::map<std::array<int, 3>, FaceTemp> fmap;
    for (int e = 0; e < m.num_tet10s(); ++e) {
        const auto& el = m.tet10_elements[e];
        for (int f = 0; f < 4; ++f) {
            int a = face_def[f][0], b = face_def[f][1], c = face_def[f][2];
            std::array<int, 3> key = {el[a], el[b], el[c]};
            std::sort(key.begin(), key.end());
            auto it = fmap.find(key);
            if (it == fmap.end()) {
                FaceTemp t;
                t.count = 1;
                t.owner = e;
                t.a = a; t.b = b; t.c = c;
                fmap[key] = t;
            } else {
                it->second.count += 1;
            }
        }
    }
    std::vector<Face> faces;
    comp_faces.assign(comp_faces.size(), {});
    double gu[6], gv[6], gw[6];
    loads_3d::TriGauss6::points(gu, gv, gw);
    for (const auto& kv : fmap) {
        if (kv.second.count != 1) continue;
        const auto& rec = kv.second;
        const auto& el = m.tet10_elements[rec.owner];
        int a = rec.a, b = rec.b, c = rec.c;
        std::array<int, 6> fn = {
            el[a], el[b], el[c],
            el[local_mid(a, b)], el[local_mid(b, c)], el[local_mid(a, c)]
        };
        Vec3 tet_c{0, 0, 0};
        for (int k = 0; k < 4; ++k) tet_c += to_vec(m.nodes[el[k]]);
        tet_c = tet_c / 4.0;
        double N[6];
        Vec3 pos, nrm;
        double jac = 0.0;
        eval_t6(m, fn, 1.0 / 3.0, 1.0 / 3.0, N, pos, nrm, jac);
        if (nrm.dot(pos - tet_c) < 0.0) {
            fn = {fn[0], fn[2], fn[1], fn[5], fn[4], fn[3]};
        }
        // centroid and area via 6-point Gauss
        Vec3 cen{0, 0, 0};
        double area = 0.0;
        for (int g = 0; g < loads_3d::TriGauss6::NGP; ++g) {
            Vec3 gp, gn;
            double gj = 0.0;
            eval_t6(m, fn, gu[g], gv[g], N, gp, gn, gj);
            double w = gj * gw[g];
            cen += gp * w;
            area += w;
            if (g == 0) nrm = gn;
        }
        cen = cen / std::max(area, 1e-30);
        // use center normal
        eval_t6(m, fn, 1.0 / 3.0, 1.0 / 3.0, N, pos, nrm, jac);
        Face face;
        face.n = fn;
        face.centroid = cen;
        face.normal = nrm;
        face.bmin = {1e30, 1e30, 1e30};
        face.bmax = {-1e30, -1e30, -1e30};
        for (int k = 0; k < 6; ++k) {
            const auto& p = m.nodes[fn[k]];
            face.bmin.x = std::min(face.bmin.x, p.x);
            face.bmin.y = std::min(face.bmin.y, p.y);
            face.bmin.z = std::min(face.bmin.z, p.z);
            face.bmax.x = std::max(face.bmax.x, p.x);
            face.bmax.y = std::max(face.bmax.y, p.y);
            face.bmax.z = std::max(face.bmax.z, p.z);
        }
        face.area = area;
        face.owner = rec.owner;
        face.comp = elem_comp[rec.owner];
        int fid = static_cast<int>(faces.size());
        faces.push_back(face);
        comp_faces[face.comp].push_back(fid);
    }
    return faces;
}

// Project a point onto a T6 boundary face and return shape function weights.
static ProjResult project_to_face(const Mesh& m, const Face& f, const Node& p) {
    ProjResult res;
    double u = 1.0 / 3.0, v = 1.0 / 3.0;
    double N[6], dNdu[6], dNdv[6];
    for (int it = 0; it < 12; ++it) {
        loads_3d::T6Face::shape_funcs(u, v, N);
        loads_3d::T6Face::shape_derivs(u, v, dNdu, dNdv);
        Vec3 S{0, 0, 0}, Su{0, 0, 0}, Sv{0, 0, 0};
        for (int i = 0; i < 6; ++i) {
            const Vec3 q = to_vec(m.nodes[f.n[i]]);
            S += q * N[i];
            Su += q * dNdu[i];
            Sv += q * dNdv[i];
        }
        Vec3 r = to_vec(p) - S;
        double a = Su.dot(Su), b = Su.dot(Sv), c = Sv.dot(Sv);
        double r1 = Su.dot(r), r2 = Sv.dot(r);
        double det = a * c - b * b;
        if (std::abs(det) < 1e-24) break;
        double du = (c * r1 - b * r2) / det;
        double dv = (a * r2 - b * r1) / det;
        u += du; v += dv;
        if (std::abs(du) + std::abs(dv) < 1e-11) break;
    }
    loads_3d::T6Face::shape_funcs(u, v, N);
    Vec3 S{0, 0, 0};
    for (int i = 0; i < 6; ++i) S += to_vec(m.nodes[f.n[i]]) * N[i];
    res.dist = (S - to_vec(p)).norm();
    res.point = S;
    res.ok = (u > -0.02 && v > -0.02 && (u + v) < 1.02);
    for (int i = 0; i < 6; ++i) res.weights[i] = N[i];
    return res;
}

// ------------------------- spatial hash grid -------------------------
static uint64_t cell_key(int ix, int iy, int iz) {
    const int64_t OFF = 1 << 19;
    return (static_cast<uint64_t>(ix + OFF)) |
           (static_cast<uint64_t>(iy + OFF) << 21) |
           (static_cast<uint64_t>(iz + OFF) << 42);
}

struct NodeGrid {
    double cell = 0.001;
    std::unordered_map<uint64_t, std::vector<int>> bins;
    void build(const Mesh& m, const std::vector<int>& nodes, double cell_size) {
        cell = cell_size;
        bins.clear();
        bins.reserve(nodes.size() * 2);
        for (int nid : nodes) {
            const auto& p = m.nodes[nid];
            int ix = static_cast<int>(std::floor(p.x / cell));
            int iy = static_cast<int>(std::floor(p.y / cell));
            int iz = static_cast<int>(std::floor(p.z / cell));
            bins[cell_key(ix, iy, iz)].push_back(nid);
        }
    }
    int nearest(const Mesh& m, int qnode, double max_dist, double* out_dist = nullptr) const {
        const auto& q = m.nodes[qnode];
        int ix = static_cast<int>(std::floor(q.x / cell));
        int iy = static_cast<int>(std::floor(q.y / cell));
        int iz = static_cast<int>(std::floor(q.z / cell));
        double best = max_dist * max_dist;
        int best_node = -1;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    auto it = bins.find(cell_key(ix + dx, iy + dy, iz + dz));
                    if (it == bins.end()) continue;
                    for (int nid : it->second) {
                        const auto& p = m.nodes[nid];
                        double ddx = p.x - q.x, ddy = p.y - q.y, ddz = p.z - q.z;
                        double d2 = ddx * ddx + ddy * ddy + ddz * ddz;
                        if (d2 <= best) {
                            best = d2;
                            best_node = nid;
                        }
                    }
                }
            }
        }
        if (out_dist) *out_dist = (best_node >= 0) ? std::sqrt(best) : 1e30;
        return best_node;
    }
};

// ------------------------- load application -------------------------
template <typename TractionFn>
static AppliedResult apply_traction(Mesh& m, const std::vector<Face>& faces,
                                    const std::vector<int>& selected,
                                    TractionFn traction) {
    double gu[6], gv[6], gw[6];
    loads_3d::TriGauss6::points(gu, gv, gw);
    AppliedResult res;
    for (int fid : selected) {
        const auto& f = faces[fid];
        Vec3 nodal[6];
        for (int i = 0; i < 6; ++i) nodal[i] = {0, 0, 0};
        for (int g = 0; g < loads_3d::TriGauss6::NGP; ++g) {
            double N[6];
            Vec3 pos, nrm;
            double jac = 0.0;
            eval_t6(m, f.n, gu[g], gv[g], N, pos, nrm, jac);
            double w = jac * gw[g];
            Vec3 t = traction(pos, nrm);
            for (int i = 0; i < 6; ++i) nodal[i] += t * (N[i] * w);
            res.force += t * w;
            res.moment += pos.cross(t * w);
            res.area += w;
        }
        for (int i = 0; i < 6; ++i) {
            int nid = f.n[i];
            if (std::abs(nodal[i].x) > 0) m.neumann.push_back({nid, 0, nodal[i].x});
            if (std::abs(nodal[i].y) > 0) m.neumann.push_back({nid, 1, nodal[i].y});
            if (std::abs(nodal[i].z) > 0) m.neumann.push_back({nid, 2, nodal[i].z});
        }
        res.faces++;
    }
    return res;
}

static std::vector<int> unique_nodes_of_faces(const std::vector<Face>& faces,
                                              const std::vector<int>& selected) {
    std::vector<int> nodes;
    for (int fid : selected) {
        for (int k = 0; k < 6; ++k) nodes.push_back(faces[fid].n[k]);
    }
    std::sort(nodes.begin(), nodes.end());
    nodes.erase(std::unique(nodes.begin(), nodes.end()), nodes.end());
    return nodes;
}

static Vec3 mean_displacement(const Mesh& m, const std::vector<double>& u,
                              const std::vector<int>& nodes) {
    Vec3 s{0, 0, 0};
    if (nodes.empty()) return s;
    for (int nid : nodes) {
        s.x += u[m.dof_index(nid, 0)];
        s.y += u[m.dof_index(nid, 1)];
        s.z += u[m.dof_index(nid, 2)];
    }
    return s / static_cast<double>(nodes.size());
}

// ------------------------- equilibrium -------------------------
struct Equilibrium {
    Vec3 f_applied, m_applied, f_react, m_react;
    double force_residual = 0.0;
    double moment_residual = 0.0;
    double free_residual = 0.0;
    double applied_force_norm = 0.0;
    double applied_moment_norm = 0.0;
    double internal_force_sum_norm = 0.0;
    double internal_moment_sum_norm = 0.0;
    double element_moment_sum_norm = 0.0;
    double tie_moment_sum_norm = 0.0;
    int constrained_nodes = 0;
};

static Equilibrium compute_equilibrium(const Mesh& m, const std::vector<double>& u,
                                       const std::vector<DirTie>& dir_ties,
                                       const std::vector<bool>& constrained_dof) {
    const int nn = m.num_nodes();
    std::vector<Vec3> f_int(nn, {0, 0, 0});
    // element internal forces
    #pragma omp parallel
    {
        std::vector<Vec3> loc(nn, {0, 0, 0});
        #pragma omp for schedule(static)
        for (int e = 0; e < m.num_tet10s(); ++e) {
            const auto& el = m.tet10_elements[e];
            std::array<Node, 10> en;
            for (int k = 0; k < 10; ++k) en[k] = m.nodes[el[k]];
            auto Ke = elements::T10Element::stiffness(en, m.material_for_element(e));
            auto dofs = elements::T10Element::dof_indices(el);
            std::array<double, 30> ue{};
            for (int i = 0; i < 30; ++i) ue[i] = u[dofs[i]];
            for (int i = 0; i < 30; ++i) {
                double s = 0.0;
                for (int j = 0; j < 30; ++j) s += Ke[i][j] * ue[j];
                int node = el[i / 3];
                int comp = i % 3;
                loc[node].x += (comp == 0) ? s : 0.0;
                loc[node].y += (comp == 1) ? s : 0.0;
                loc[node].z += (comp == 2) ? s : 0.0;
            }
        }
        #pragma omp critical
        for (int i = 0; i < nn; ++i) f_int[i] += loc[i];
    }
    Vec3 elem_moment{0, 0, 0};
    for (int i = 0; i < nn; ++i) elem_moment += node_pos(m, i).cross(f_int[i]);
    // tie constraint internal forces
    Vec3 f_int_before_ties_moment = elem_moment;
    for (const auto& tc : m.tie_constraints) {
        int s = tc.slave_node;
        Vec3 rvec{0, 0, 0};
        for (int d = 0; d < 3; ++d) {
            double us = u[m.dof_index(s, d)];
            double um = 0.0;
            for (size_t i = 0; i < tc.master_nodes.size(); ++i)
                um += tc.weights[i] * u[m.dof_index(tc.master_nodes[i], d)];
            double f = tc.k * (us - um);
            if (d == 0) rvec.x = f;
            if (d == 1) rvec.y = f;
            if (d == 2) rvec.z = f;
        }
        f_int[s] += rvec;
        for (size_t i = 0; i < tc.master_nodes.size(); ++i) {
            f_int[tc.master_nodes[i]] -= rvec * tc.weights[i];
        }
    }
    // directional tie internal forces
    for (const auto& dt : dir_ties) {
        int s = dt.slave_node;
        double q = 0.0;
        for (int d = 0; d < 3; ++d) {
            double dc = (d == 0) ? dt.dir.x : (d == 1) ? dt.dir.y : dt.dir.z;
            q += dc * u[m.dof_index(s, d)];
        }
        for (int i = 0; i < 10; ++i) {
            int mn = dt.master_nodes[i];
            double w = dt.weights[i];
            if (w == 0.0 || mn < 0) continue;
            for (int d = 0; d < 3; ++d) {
                double dc = (d == 0) ? dt.dir.x : (d == 1) ? dt.dir.y : dt.dir.z;
                q -= w * dc * u[m.dof_index(mn, d)];
            }
        }
        Vec3 f = dt.dir * (dt.k * q);
        f_int[s] += f;
        for (int i = 0; i < 10; ++i) {
            if (dt.master_nodes[i] < 0 || dt.weights[i] == 0.0) continue;
            f_int[dt.master_nodes[i]] -= f * dt.weights[i];
        }
    }
    // optional point spring internal forces (unused in study)
    for (const auto& sp : m.springs) {
        int a = sp.node_a, b = sp.node_b;
        for (int d = 0; d < 3; ++d) {
            double du = u[m.dof_index(a, d)] - u[m.dof_index(b, d)];
            double f = sp.k * du;
            if (d == 0) { f_int[a].x += f; f_int[b].x -= f; }
            if (d == 1) { f_int[a].y += f; f_int[b].y -= f; }
            if (d == 2) { f_int[a].z += f; f_int[b].z -= f; }
        }
    }
    std::vector<Vec3> f_ext(nn, {0, 0, 0});
    for (const auto& bc : m.neumann) {
        if (bc.node < 0 || bc.node >= nn || bc.dof < 0 || bc.dof >= 3) continue;
        if (bc.dof == 0) f_ext[bc.node].x += bc.value;
        if (bc.dof == 1) f_ext[bc.node].y += bc.value;
        if (bc.dof == 2) f_ext[bc.node].z += bc.value;
    }
    Equilibrium eq;
    Vec3 if_sum{0, 0, 0}, im_sum{0, 0, 0}, tie_mom{0, 0, 0};
    for (int i = 0; i < nn; ++i) {
        if_sum += f_int[i];
        Vec3 t = node_pos(m, i).cross(f_int[i]);
        im_sum += t;
        tie_mom += t;
    }
    eq.internal_force_sum_norm = if_sum.norm();
    eq.internal_moment_sum_norm = im_sum.norm();
    eq.element_moment_sum_norm = elem_moment.norm();
    eq.tie_moment_sum_norm = (im_sum - elem_moment).norm();
    double free_res2 = 0.0;
    double f_abs_sum = 0.0;
    for (int i = 0; i < nn; ++i) {
        eq.f_applied += f_ext[i];
        f_abs_sum += f_ext[i].norm();
        eq.m_applied += node_pos(m, i).cross(f_ext[i]);
        for (int d = 0; d < 3; ++d) {
            int dof = m.dof_index(i, d);
            Vec3 r = f_int[i] - f_ext[i];
            double rv = (d == 0) ? r.x : (d == 1) ? r.y : r.z;
            if (constrained_dof[dof]) {
                Vec3 reac{0, 0, 0};
                if (d == 0) reac.x = rv;
                if (d == 1) reac.y = rv;
                if (d == 2) reac.z = rv;
                eq.f_react += reac;
                eq.m_react += node_pos(m, i).cross(reac);
            } else {
                free_res2 += rv * rv;
            }
        }
    }
    for (int i = 0; i < nn; ++i) {
        if (constrained_dof[m.dof_index(i, 0)]) eq.constrained_nodes++;
    }
    eq.applied_force_norm = eq.f_applied.norm();
    eq.applied_moment_norm = eq.m_applied.norm();
    double denom_f = (eq.applied_force_norm < 1e-3 * f_abs_sum)
                         ? std::max(f_abs_sum, 1e-9)
                         : std::max(eq.applied_force_norm, 1e-9);
    eq.force_residual = (eq.f_applied + eq.f_react).norm() / denom_f;
    eq.moment_residual = (eq.m_applied + eq.m_react).norm() /
                         std::max(eq.applied_moment_norm, 1e-9);
    eq.free_residual = std::sqrt(free_res2) / denom_f;
    return eq;
}

static void write_static_bin(const std::string& path, const Mesh& m,
                             const std::vector<double>& u,
                             const std::vector<double>& nodal_vm) {
    std::ofstream out(path, std::ios::binary);
    int32_t nn = m.num_nodes();
    int32_t nt = m.num_tet10s();
    out.write(reinterpret_cast<const char*>(&nn), sizeof(int32_t));
    out.write(reinterpret_cast<const char*>(&nt), sizeof(int32_t));
    std::vector<double> buf(3 * static_cast<size_t>(nn));
    for (int i = 0; i < nn; ++i) {
        buf[3 * i] = u[m.dof_index(i, 0)];
        buf[3 * i + 1] = u[m.dof_index(i, 1)];
        buf[3 * i + 2] = u[m.dof_index(i, 2)];
    }
    out.write(reinterpret_cast<const char*>(buf.data()),
              static_cast<std::streamsize>(buf.size() * sizeof(double)));
    out.write(reinterpret_cast<const char*>(nodal_vm.data()),
              static_cast<std::streamsize>(nodal_vm.size() * sizeof(double)));
}

static void write_modes_bin(const std::string& path, const Mesh& m,
                            const std::vector<std::vector<double>>& modes) {
    std::ofstream out(path, std::ios::binary);
    int32_t nm = static_cast<int32_t>(modes.size());
    int32_t nn = m.num_nodes();
    out.write(reinterpret_cast<const char*>(&nm), sizeof(int32_t));
    out.write(reinterpret_cast<const char*>(&nn), sizeof(int32_t));
    std::vector<float> buf(3 * static_cast<size_t>(nn));
    for (const auto& phi : modes) {
        for (int i = 0; i < nn; ++i) {
            buf[3 * i] = static_cast<float>(phi[m.dof_index(i, 0)]);
            buf[3 * i + 1] = static_cast<float>(phi[m.dof_index(i, 1)]);
            buf[3 * i + 2] = static_cast<float>(phi[m.dof_index(i, 2)]);
        }
        out.write(reinterpret_cast<const char*>(buf.data()),
                  static_cast<std::streamsize>(buf.size() * sizeof(float)));
    }
}

// ------------------------- main -------------------------
int main(int argc, char* argv[]) {
    if (argc < 8) {
        std::cerr << "Usage: hand_study <mesh.msh> <study_config.json> <pose_key> "
                     "<case: pinch|grasp|lateral|modal> <load_N> <sign_or_thumb_N> "
                     "<out_prefix> [num_modes]\n";
        return 2;
    }
    std::string mesh_path = argv[1];
    std::string cfg_path = argv[2];
    std::string pose = argv[3];
    std::string load_case = argv[4];
    double load_n = std::stod(argv[5]);
    double second_param = std::stod(argv[6]);
    std::string out_prefix = argv[7];
    int num_modes = (argc >= 9) ? std::stoi(argv[8]) : 6;

    fs::create_directories(fs::path(out_prefix).parent_path());

    auto cfg = json::Value::parse_file(cfg_path);
    json::Value mats_cfg = cfg.at("materials");
    json::Value comp_mat_cfg = cfg.at("component_material");
    json::Value cad_vol_cfg = cfg.at("cad_volumes_mm3").at(pose);
    json::Value pads_cfg = cfg.at("pads").at(pose);
    json::Value tie_cfg = cfg.at("tie_parameters");
    json::Value wrist_cfg = cfg.at("wrist_interface");

    std::map<std::string, Pad> pads;
    for (const auto& kv : pads_cfg.obj_val) {
        const auto& pv = kv.second;
        Pad p;
        p.name = kv.first;
        p.distal = pv.at("distal").as_string();
        p.pad_center_m = get_vec(pv.at("pad_center_mm")) / 1000.0;
        p.outer_center_m = get_vec(pv.at("outer_center_mm")) / 1000.0;
        p.inner_center_m = get_vec(pv.at("inner_center_mm")) / 1000.0;
        p.normal = get_vec(pv.at("normal"));
        p.u_axis = get_vec(pv.at("u_axis"));
        p.v_axis = get_vec(pv.at("v_axis"));
        p.area_m2 = pv.at("outer_face_area_mm2").as_double() * 1e-6;
        auto ex = pv.at("outer_extents_mm").items();
        p.ext_u_m = ex.at(0).as_double() * 1e-3;
        p.ext_v_m = ex.at(1).as_double() * 1e-3;
        p.thickness_m = pv.at("thickness_mm").as_double() * 1e-3;
        p.mass_kg = pv.at("pad_mass_kg").as_double();
        pads[p.name] = p;
    }

    std::cout << "=== CrucibleFEA Humanoid Hand Study ===" << std::endl;
    std::cout << "Mesh: " << mesh_path << "\nPose: " << pose
              << " Case: " << load_case << " load=" << load_n << " N" << std::endl;

    auto t_load0 = std::chrono::high_resolution_clock::now();
    Mesh m = gmsh_io::load_msh(mesh_path);
    auto t_load1 = std::chrono::high_resolution_clock::now();
    std::cout << "Loaded T10 mesh: " << m.num_nodes() << " nodes, "
              << m.num_tet10s() << " tets, " << m.num_dofs() << " DOFs ("
              << std::chrono::duration<double>(t_load1 - t_load0).count() << " s)"
              << std::endl;

    // Build component table from volume sets.
    std::vector<Comp> comps;
    std::unordered_map<std::string, int> comp_by_name;
    int next_comp = 0;
    for (const auto& kv : m.volume_sets) {
        Comp c;
        c.name = kv.first;
        c.id = next_comp++;
        c.elems = kv.second;
        c.is_pin = (c.name.find("_pins_") != std::string::npos) ||
                   (c.name.rfind("actuator_pins", 0) == 0);
        c.is_pad = (c.name.size() >= 4 && c.name.substr(c.name.size() - 4) == "_pad");
        comp_by_name[c.name] = c.id;
        comps.push_back(c);
    }
    const int n_comp = static_cast<int>(comps.size());
    std::vector<int> elem_comp(m.num_tet10s(), -1);
    for (auto& c : comps) {
        for (int e : c.elems) elem_comp[e] = c.id;
        for (int e : c.elems) {
            const auto& el = m.tet10_elements[e];
            for (int k = 0; k < 10; ++k) c.nodes.push_back(el[k]);
            for (int k = 0; k < 4; ++k) c.corner_nodes.push_back(el[k]);
        }
        std::sort(c.nodes.begin(), c.nodes.end());
        c.nodes.erase(std::unique(c.nodes.begin(), c.nodes.end()), c.nodes.end());
        std::sort(c.corner_nodes.begin(), c.corner_nodes.end());
        c.corner_nodes.erase(std::unique(c.corner_nodes.begin(), c.corner_nodes.end()),
                             c.corner_nodes.end());
    }
    std::vector<int> node_comp(m.num_nodes(), -1);
    for (const auto& c : comps) {
        for (int nid : c.nodes) {
            if (node_comp[nid] < 0) node_comp[nid] = c.id;
        }
    }

    // Material properties per component, with CAD-exact density correction.
    std::map<std::string, Material> base_mats;
    std::map<std::string, double> base_Sy;
    for (const auto& kv : mats_cfg.obj_val) {
        const auto& mv = kv.second;
        Material mat{};
        mat.E = get_number(mv, "E_Pa");
        mat.nu = get_number(mv, "nu");
        mat.rho = get_number(mv, "rho_kg_m3");
        mat.alpha = 510.0;  // unused placeholder; reset below
        mat.k = 0.0; mat.cp = 0.0;
        mat.alpha = 0.0;
        base_mats[kv.first] = mat;
        base_Sy[kv.first] = get_number(mv, "Sy_Pa");
    }
    m.materials.clear();
    m.element_material_ids.assign(m.num_tet10s(), 0);
    for (auto& c : comps) {
        // mesh volume from corners
        double vol = 0.0;
        for (int e : c.elems) {
            const auto& el = m.tet10_elements[e];
            Vec3 p0 = node_pos(m, el[0]), p1 = node_pos(m, el[1]);
            Vec3 p2 = node_pos(m, el[2]), p3 = node_pos(m, el[3]);
            vol += std::abs((p1 - p0).cross(p2 - p0).dot(p3 - p0)) / 6.0;
        }
        c.mesh_volume_m3 = vol;
        const auto* cv = cad_vol_cfg.find(c.name);
        c.cad_volume_m3 = cv ? cv->as_double() * 1e-9 : vol;
        std::string mname = comp_mat_cfg.at(c.name).as_string();
        Material mc = base_mats.at(mname);
        c.E = mc.E; c.nu = mc.nu; c.Sy = base_Sy.at(mname);
        c.is_steel = (mname == "17-4PH H900");
        double scale = (vol > 1e-15) ? (c.cad_volume_m3 / vol) : 1.0;
        c.rho_eff = mc.rho * scale;
        mc.rho = c.rho_eff;
        c.material_id = static_cast<int>(m.materials.size());
        m.materials.push_back(mc);
        for (int e : c.elems) m.element_material_ids[e] = c.material_id;
        Vec3 ctr{0, 0, 0};
        for (int nid : c.corner_nodes) ctr += node_pos(m, nid);
        c.center_m = ctr / std::max<size_t>(1, c.corner_nodes.size());
    }
    m.mat = m.materials.empty() ? Material{} : m.materials[0];

    // ------------------------- actuator submodel branch -------------------------
    if (load_case == "submodel") {
        std::vector<std::vector<int>> comp_faces(n_comp);
        auto faces = build_boundary_faces(m, elem_comp, comp_faces);
        std::cout << "Submodel boundary T6 faces: " << faces.size() << std::endl;
        auto cid = [&](const std::string& n) { return comp_by_name.at(n); };
        auto ccenter = [&](const std::string& n) { return comps[cid(n)].center_m; };

        // Actuator axis from slider_rod PCA, oriented housing -> clevis.
        int rod_id = cid("actuator_1_slider_rod");
        Vec3 mean{0, 0, 0};
        for (int nid : comps[rod_id].corner_nodes) mean += node_pos(m, nid);
        mean = mean / static_cast<double>(comps[rod_id].corner_nodes.size());
        double C[3][3] = {};
        for (int nid : comps[rod_id].corner_nodes) {
            Vec3 d = node_pos(m, nid) - mean;
            double dv[3] = {d.x, d.y, d.z};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) C[i][j] += dv[i] * dv[j];
        }
        Vec3 axis{1, 0, 0};
        for (int it = 0; it < 60; ++it) {
            Vec3 w{C[0][0] * axis.x + C[0][1] * axis.y + C[0][2] * axis.z,
                   C[1][0] * axis.x + C[1][1] * axis.y + C[1][2] * axis.z,
                   C[2][0] * axis.x + C[2][1] * axis.y + C[2][2] * axis.z};
            double nn = w.norm();
            if (nn < 1e-30) break;
            axis = w / nn;
        }
        Vec3 housing_c = ccenter("actuator_1_housing");
        Vec3 clevis_c = ccenter("actuator_1_clevis");
        if (axis.dot(clevis_c - housing_c) < 0.0) axis = axis * -1.0;
        Vec3 p0 = mean;
        std::cout << "Submodel actuator axis: [" << axis.x << ", " << axis.y << ", "
                  << axis.z << "]" << std::endl;

        // Locked projected ties between submodel bodies.
        auto tie_locked = [&](const std::string& na, const std::string& nb, double rad) {
            int ca = cid(na), cb = cid(nb);
            int ties = 0;
            auto do_pass = [&](int slave, int master) {
                int cnt = 0;
                int seen = 0;
                for (int nid : comps[slave].nodes) {
                    if ((seen++ % 3) != 0) continue;
                    const auto& p = m.nodes[nid];
                    double best = rad;
                    int bestf = -1;
                    ProjResult bestpr;
                    for (int fid : comp_faces[master]) {
                        const auto& f = faces[fid];
                        if (p.x < f.bmin.x - rad || p.x > f.bmax.x + rad ||
                            p.y < f.bmin.y - rad || p.y > f.bmax.y + rad ||
                            p.z < f.bmin.z - rad || p.z > f.bmax.z + rad) continue;
                        ProjResult pr = project_to_face(m, f, p);
                        if (!pr.ok || pr.dist > best) continue;
                        if (!compute_extrap_weights(m, f.owner, to_vec(p), pr.w10)) continue;
                        pr.wmax = 0.0;
                        for (double w : pr.w10) pr.wmax = std::max(pr.wmax, std::abs(w));
                        if (pr.wmax > 20.0) continue;
                        best = pr.dist;
                        bestf = fid;
                        bestpr = pr;
                    }
                    if (bestf >= 0) {
                        const auto& f = faces[bestf];
                        const auto& el = m.tet10_elements[f.owner];
                        TieConstraint tc;
                        tc.slave_node = nid;
                        tc.comp = -1;
                        tc.k = 1.0e9;
                        for (int i = 0; i < 10; ++i) {
                            tc.master_nodes.push_back(el[i]);
                            tc.weights.push_back(bestpr.w10[i]);
                        }
                        m.tie_constraints.push_back(tc);
                        cnt++;
                    }
                }
                return cnt;
            };
            ties = do_pass(ca, cb);
            if (ties < 6) ties += do_pass(cb, ca);
            std::cout << "  submodel locked tie " << na << " -> " << nb
                      << ": " << ties << " constraints" << std::endl;
            return ties;
        };
        tie_locked("actuator_1_screw", "actuator_1_housing", 0.85e-3);
        tie_locked("actuator_1_collar", "actuator_1_housing", 0.35e-3);
        tie_locked("actuator_1_clevis", "actuator_1_jam_nut", 0.35e-3);
        tie_locked("actuator_1_clevis", "actuator_1_slider_rod", 0.35e-3);
        tie_locked("actuator_1_jam_nut", "actuator_1_slider_rod", 0.35e-3);
        tie_locked("actuator_1_slider_rod", "actuator_1_nut", 0.35e-3);

        // Directional ties: nut-screw axial + radial, key-slot tangential.
        std::vector<DirTie> dir_ties;
        auto add_dir = [&](int slave, int slave_comp, int master_face,
                           const ProjResult& pr, const Vec3& dir, double k) {
            DirTie dt;
            dt.slave_node = slave;
            dt.slave_comp = slave_comp;
            dt.master_comp = faces[master_face].comp;
            dt.kind = 3;
            const auto& el = m.tet10_elements[faces[master_face].owner];
            for (int i = 0; i < 10; ++i) {
                dt.master_nodes[i] = el[i];
                dt.weights[i] = pr.w10[i];
            }
            dt.dir = dir;
            dt.k = k;
            dir_ties.push_back(dt);
        };
        auto project_node = [&](int nid, const std::vector<int>& cand, double rad,
                                ProjResult& best) {
            const auto& p = m.nodes[nid];
            double bestd = rad;
            int bestf = -1;
            for (int fid : cand) {
                const auto& f = faces[fid];
                if (p.x < f.bmin.x - rad || p.x > f.bmax.x + rad ||
                    p.y < f.bmin.y - rad || p.y > f.bmax.y + rad ||
                    p.z < f.bmin.z - rad || p.z > f.bmax.z + rad) continue;
                ProjResult pr = project_to_face(m, f, p);
                if (!pr.ok || pr.dist > bestd) continue;
                if (!compute_extrap_weights(m, f.owner, to_vec(p), pr.w10)) continue;
                pr.wmax = 0.0;
                for (double w : pr.w10) pr.wmax = std::max(pr.wmax, std::abs(w));
                if (pr.wmax > 20.0) continue;
                bestd = pr.dist;
                bestf = fid;
                best = pr;
            }
            return bestf;
        };
        int nut_id = cid("actuator_1_nut");
        int screw_id = cid("actuator_1_screw");
        int hsg_id = cid("actuator_1_housing");
        int nut_screw_axial = 0, nut_screw_radial = 0, key_slot_ties = 0;
        Vec3 key_sum{0, 0, 0};
        int key_cnt = 0;
        int nut_seen = 0;
        for (int nid : comps[nut_id].nodes) {
            Vec3 rel = node_pos(m, nid) - p0;
            double s = rel.dot(axis);
            Vec3 perp = rel - axis * s;
            double r = perp.norm();
            if (r > 3.5e-3) { key_sum += node_pos(m, nid); key_cnt++; }
            if ((nut_seen++ % 2) != 0) continue;
            if (r > 1.35e-3 && r < 2.05e-3) {
                ProjResult pr;
                int mf = project_node(nid, comp_faces[screw_id], 0.45e-3, pr);
                if (mf >= 0) {
                    add_dir(nid, nut_id, mf, pr, axis, 1.0e9);
                    nut_screw_axial++;
                    Vec3 rdir = perp / std::max(r, 1e-12);
                    add_dir(nid, nut_id, mf, pr, rdir, 1.0e9);
                    nut_screw_radial++;
                }
            }
        }
        if (key_cnt == 0) { std::cerr << "ERROR: no key nodes found\n"; return 6; }
        Vec3 key_centroid = key_sum / static_cast<double>(key_cnt);
        Vec3 key_rel = key_centroid - p0;
        Vec3 key_radial = key_rel - axis * key_rel.dot(axis);
        key_radial = key_radial / key_radial.norm();
        Vec3 key_tangent = axis.cross(key_radial);
        key_tangent = key_tangent / key_tangent.norm();
        double key_s_min = 1e30, key_s_max = -1e30;
        int key_seen = 0;
        for (int nid : comps[nut_id].nodes) {
            Vec3 rel = node_pos(m, nid) - p0;
            double s = rel.dot(axis);
            Vec3 perp = rel - axis * s;
            if (perp.norm() > 3.5e-3) {
                key_s_min = std::min(key_s_min, s);
                key_s_max = std::max(key_s_max, s);
                if ((key_seen++ % 2) != 0) continue;
                ProjResult pr;
                int mf = project_node(nid, comp_faces[hsg_id], 0.50e-3, pr);
                if (mf >= 0) {
                    add_dir(nid, nut_id, mf, pr, key_tangent, 1.0e9);
                    key_slot_ties++;
                }
            }
        }
        std::cout << "  submodel nut-screw axial ties: " << nut_screw_axial
                  << ", radial ties: " << nut_screw_radial
                  << ", key-slot tangential ties: " << key_slot_ties
                  << " (key nodes " << key_cnt << ")" << std::endl;
        if (key_slot_ties < 4) { std::cerr << "ERROR: key-slot ties missing\n"; return 6; }

        // Fix lower base anchor lug bore (Ø3.10 H7 along world X at rear pin).
        Vec3 anchor_c{-27.0e-3, -5.0e-3, 24.0e-3};
        double anchor_r = 1.55e-3;
        std::vector<bool> constrained_dof(m.num_dofs(), false);
        int fixed_nodes = 0;
        for (int nid : comps[hsg_id].nodes) {
            const auto& p = m.nodes[nid];
            if (std::abs(p.x - anchor_c.x) > 4.3e-3) continue;
            double rr = std::hypot(p.y - anchor_c.y, p.z - anchor_c.z);
            if (std::abs(rr - anchor_r) > 0.14e-3) continue;
            fixed_nodes++;
            for (int d = 0; d < 3; ++d) {
                int dof = m.dof_index(nid, d);
                if (!constrained_dof[dof]) {
                    constrained_dof[dof] = true;
                    m.dirichlet.push_back({nid, d, 0.0});
                }
            }
        }
        if (fixed_nodes < 12) {
            std::cerr << "ERROR: submodel anchor bore nodes found " << fixed_nodes << "\n";
            return 6;
        }
        std::cout << "Submodel anchor bore fixed nodes: " << fixed_nodes << std::endl;

        // Loads: axial force at upper clevis pin bore + reactive nut torque.
        double sign = (second_param >= 0.0) ? 1.0 : -1.0;
        double F_signed = sign * load_n;
        double pitch = 0.001;  // 1.0 mm
        double eta = 0.35;
        double torque = F_signed * pitch / (2.0 * M_PI * eta);
        Vec3 horn_c{-29.25e-3, 8.9283e-3, 81.7391e-3};
        int clevis_id = cid("actuator_1_clevis");
        std::vector<int> clevis_bore_nodes;
        for (int nid : comps[clevis_id].nodes) {
            const auto& p = m.nodes[nid];
            if (std::abs(p.x - horn_c.x) > 4.3e-3) continue;
            double rr = std::hypot(p.y - horn_c.y, p.z - horn_c.z);
            if (std::abs(rr - 1.55e-3) <= 0.14e-3) clevis_bore_nodes.push_back(nid);
        }
        if (clevis_bore_nodes.size() < 12) {
            std::cerr << "ERROR: clevis bore nodes found " << clevis_bore_nodes.size() << "\n";
            return 6;
        }
        double f_per = F_signed / static_cast<double>(clevis_bore_nodes.size());
        for (int nid : clevis_bore_nodes) {
            m.neumann.push_back({nid, 0, axis.x * f_per});
            m.neumann.push_back({nid, 1, axis.y * f_per});
            m.neumann.push_back({nid, 2, axis.z * f_per});
        }
        // Pure moment about the actuator axis on the nut (zero net force);
        // the anti-rotation key/slot tangential ties react the torque.
        Vec3 rmean{0, 0, 0};
        std::vector<Vec3> rperp(comps[nut_id].nodes.size());
        for (size_t i = 0; i < comps[nut_id].nodes.size(); ++i) {
            Vec3 rel = node_pos(m, comps[nut_id].nodes[i]) - p0;
            Vec3 rp = rel - axis * rel.dot(axis);
            rperp[i] = rp;
            rmean += rp;
        }
        rmean = rmean / static_cast<double>(rperp.size());
        double sumr2 = 0.0;
        for (auto& rp : rperp) { rp = rp - rmean; sumr2 += rp.dot(rp); }
        double c_torque = (sumr2 > 0.0) ? torque / sumr2 : 0.0;
        for (size_t i = 0; i < comps[nut_id].nodes.size(); ++i) {
            int nid = comps[nut_id].nodes[i];
            Vec3 f = axis.cross(rperp[i]) * c_torque;
            m.neumann.push_back({nid, 0, f.x});
            m.neumann.push_back({nid, 1, f.y});
            m.neumann.push_back({nid, 2, f.z});
        }
        std::cout << "Submodel loads: F=" << F_signed << " N along axis, T="
                  << torque << " N*m, clevis bore nodes=" << clevis_bore_nodes.size()
                  << std::endl;

        // Solve.
        auto K_coo = fea::assemble(m, IntegrationType::FULL);
        add_all_dir_ties_matrix(K_coo, m, dir_ties);
        auto K_csr = K_coo.to_csr();
        std::cout << "Submodel assembled CSR " << K_csr.nrows << " DOFs, "
                  << K_csr.values.size() << " nonzeros" << std::endl;
        auto rhs = fea::build_rhs(m);
        auto rhs_orig = rhs;
        fea::apply_dirichlet_elimination(K_csr, rhs, m);
        auto ts0 = std::chrono::high_resolution_clock::now();
        std::vector<double> u = solve_eigen_ldlt(K_csr, rhs);
        auto ts1 = std::chrono::high_resolution_clock::now();
        std::cout << "Submodel direct solve time " << std::chrono::duration<double>(ts1 - ts0).count()
                  << " s" << std::endl;
        auto stresses = postprocess::compute_all_stresses(m, u);
        Equilibrium eq = compute_equilibrium(m, u, dir_ties, constrained_dof);

        std::vector<double> nodal_sum(m.num_nodes(), 0.0);
        std::vector<int> nodal_cnt(m.num_nodes(), 0);
        for (int e = 0; e < m.num_tet10s(); ++e) {
            const auto& el = m.tet10_elements[e];
            for (int k = 0; k < 10; ++k) {
                nodal_sum[el[k]] += stresses[e].von_mises;
                nodal_cnt[el[k]] += 1;
            }
        }
        std::vector<double> nodal_vm(m.num_nodes(), 0.0);
        double global_nodal_vm = 0.0;
        for (int i = 0; i < m.num_nodes(); ++i) {
            if (nodal_cnt[i] > 0) nodal_vm[i] = nodal_sum[i] / nodal_cnt[i];
            global_nodal_vm = std::max(global_nodal_vm, nodal_vm[i]);
        }
        write_static_bin(out_prefix + "_results.bin", m, u, nodal_vm);

        json::Value out = json::Value::object();
        out.set("case", json::Value::string("submodel"));
        out.set("pose", json::Value::string(pose));
        out.set("mesh", json::Value::string(mesh_path));
        out.set("nodes", json::Value::number(m.num_nodes()));
        out.set("tet10s", json::Value::number(m.num_tet10s()));
        out.set("dofs", json::Value::number(m.num_dofs()));
        out.set("structural_components", json::Value::number(n_comp));
        out.set("anchor_bore_fixed_nodes", json::Value::number(fixed_nodes));
        out.set("clevis_bore_nodes", json::Value::number(static_cast<double>(clevis_bore_nodes.size())));
        out.set("nut_screw_axial_ties", json::Value::number(nut_screw_axial));
        out.set("nut_screw_radial_ties", json::Value::number(nut_screw_radial));
        out.set("key_slot_tangential_ties", json::Value::number(key_slot_ties));
        out.set("axial_force_N", json::Value::number(F_signed));
        out.set("load_sign", json::Value::string(sign > 0 ? "tension" : "compression"));
        out.set("nut_torque_Nm", json::Value::number(torque));
        put_vec(out, "actuator_axis", axis);
        put_vec(out, "key_centroid_mm", key_centroid, 1000.0);

        json::Value eqj = json::Value::object();
        put_vec(eqj, "applied_force_N", eq.f_applied);
        put_vec(eqj, "applied_moment_Nm", eq.m_applied);
        put_vec(eqj, "reaction_force_N", eq.f_react);
        put_vec(eqj, "reaction_moment_Nm", eq.m_react);
        eqj.set("force_residual", json::Value::number(eq.force_residual));
        eqj.set("moment_residual", json::Value::number(eq.moment_residual));
        eqj.set("free_dof_force_residual", json::Value::number(eq.free_residual));
        eqj.set("constrained_nodes", json::Value::number(eq.constrained_nodes));
        out.set("equilibrium", eqj);

        double global_disp = 0.0;
        for (int i = 0; i < m.num_nodes(); ++i) {
            double um = std::sqrt(std::pow(u[m.dof_index(i, 0)], 2) +
                                  std::pow(u[m.dof_index(i, 1)], 2) +
                                  std::pow(u[m.dof_index(i, 2)], 2));
            global_disp = std::max(global_disp, um);
        }
        out.set("max_displacement_mm", json::Value::number(global_disp * 1000.0));

        json::Value comp_stress = json::Value::object();
        double min_fos_al = 1e30, min_fos_steel = 1e30;
        std::string min_fos_al_comp, min_fos_steel_comp;
        for (const auto& c : comps) {
            double peak = 0.0, peak_nodal = 0.0;
            int peak_elem = -1;
            for (int e : c.elems) {
                double vm = stresses[e].von_mises;
                if (vm > peak) { peak = vm; peak_elem = e; }
            }
            for (int nid : c.nodes) peak_nodal = std::max(peak_nodal, nodal_vm[nid]);
            json::Value cj = json::Value::object();
            cj.set("material", json::Value::string(c.is_steel ? "17-4PH H900" : "Al 7075-T6"));
            cj.set("Sy_MPa", json::Value::number(c.Sy / 1e6));
            cj.set("peak_elem_vm_MPa", json::Value::number(peak / 1e6));
            cj.set("peak_nodal_vm_MPa", json::Value::number(peak_nodal / 1e6));
            if (peak > 0.0) {
                cj.set("min_yield_fos", json::Value::number(c.Sy / peak));
                if (c.is_steel) {
                    if (c.Sy / peak < min_fos_steel) { min_fos_steel = c.Sy / peak; min_fos_steel_comp = c.name; }
                } else {
                    if (c.Sy / peak < min_fos_al) { min_fos_al = c.Sy / peak; min_fos_al_comp = c.name; }
                }
            }
            comp_stress.set(c.name, cj);
        }
        out.set("component_stress", comp_stress);
        out.set("global_peak_elem_vm_MPa", json::Value::number([&]() {
            double pk = 0.0;
            for (const auto& st : stresses) pk = std::max(pk, st.von_mises);
            return pk / 1e6;
        }()));
        out.set("global_peak_nodal_vm_MPa", json::Value::number(global_nodal_vm / 1e6));
        out.set("min_yield_fos_aluminum", json::Value::number(min_fos_al));
        out.set("min_yield_fos_aluminum_component", json::Value::string(min_fos_al_comp));
        out.set("min_yield_fos_steel", json::Value::number(min_fos_steel));
        out.set("min_yield_fos_steel_component", json::Value::string(min_fos_steel_comp));

        // Submodel regional stresses.
        double slot_peak = 0.0, key_peak = 0.0, clevis_peak = 0.0, rod_peak = 0.0;
        for (int e : comps[hsg_id].elems) {
            const auto& el = m.tet10_elements[e];
            Vec3 ec{0, 0, 0};
            for (int k = 0; k < 4; ++k) ec += node_pos(m, el[k]);
            ec = ec / 4.0;
            Vec3 rel = ec - p0;
            double s = rel.dot(axis);
            Vec3 perp = rel - axis * s;
            double r = perp.norm();
            if (r >= 2.8e-3 && r <= 5.4e-3 && s >= key_s_min - 2.5e-3 &&
                s <= key_s_max + 2.5e-3 && r > 1e-12) {
                Vec3 ru = perp / r;
                if (ru.dot(key_radial) > 0.0)
                    slot_peak = std::max(slot_peak, stresses[e].von_mises);
            }
        }
        for (int e : comps[nut_id].elems) {
            const auto& el = m.tet10_elements[e];
            Vec3 ec{0, 0, 0};
            for (int k = 0; k < 4; ++k) ec += node_pos(m, el[k]);
            ec = ec / 4.0;
            Vec3 rel = ec - p0;
            double s = rel.dot(axis);
            Vec3 perp = rel - axis * s;
            if (perp.norm() > 3.4e-3) key_peak = std::max(key_peak, stresses[e].von_mises);
        }
        for (int e : comps[clevis_id].elems) clevis_peak = std::max(clevis_peak, stresses[e].von_mises);
        for (int e : comps[rod_id].elems) rod_peak = std::max(rod_peak, stresses[e].von_mises);
        json::Value rj = json::Value::object();
        rj.set("barrel_palmar_slot_wall_peak_vm_MPa", json::Value::number(slot_peak / 1e6));
        rj.set("anti_rotation_key_peak_vm_MPa", json::Value::number(key_peak / 1e6));
        rj.set("hollow_pushrod_peak_vm_MPa", json::Value::number(rod_peak / 1e6));
        rj.set("clevis_ear_tearout_peak_vm_MPa", json::Value::number(clevis_peak / 1e6));
        rj.set("barrel_housing_peak_vm_MPa",
               json::Value::number(comp_stress.at("actuator_1_housing").at("peak_elem_vm_MPa").as_double()));
        rj.set("traveling_nut_peak_vm_MPa",
               json::Value::number(comp_stress.at("actuator_1_nut").at("peak_elem_vm_MPa").as_double()));
        rj.set("gland_collar_peak_vm_MPa",
               json::Value::number(comp_stress.at("actuator_1_collar").at("peak_elem_vm_MPa").as_double()));
        rj.set("lead_screw_peak_vm_MPa",
               json::Value::number(comp_stress.at("actuator_1_screw").at("peak_elem_vm_MPa").as_double()));
        out.set("submodel_regions", rj);

        // Clevis bore deflection.
        double axial_sum = 0.0;
        for (int nid : clevis_bore_nodes) {
            Vec3 du{u[m.dof_index(nid, 0)], u[m.dof_index(nid, 1)], u[m.dof_index(nid, 2)]};
            axial_sum += du.dot(axis);
        }
        double axial_mean = axial_sum / static_cast<double>(clevis_bore_nodes.size());
        out.set("clevis_bore_mean_axial_disp_mm", json::Value::number(axial_mean * 1000.0));
        json::Value dj = json::Value::object();
        dj.set("clevis_bore_mean_axial_disp_mm", json::Value::number(axial_mean * 1000.0));
        out.set("deflections", dj);
        out.set("results_bin", json::Value::string(out_prefix + "_results.bin"));
        std::ofstream js(out_prefix + ".json");
        js << out.dump(true) << std::endl;
        std::cout << "Submodel solve complete. Peak VM: "
                  << out.at("global_peak_elem_vm_MPa").as_double() << " MPa; equilibrium "
                  << eq.force_residual << " / " << eq.moment_residual << std::endl;
        return 0;
    }

    // Add retained pad point masses to nearest distal nodes (modal mass).
    if (load_case == "modal") {
        for (const auto& kv : pads) {
            const Pad& p = kv.second;
            int distal_id = comp_by_name.at(p.distal);
            int best = -1;
            double best_d = 1e30;
            for (int nid : comps[distal_id].nodes) {
                double d = (node_pos(m, nid) - p.pad_center_m).norm();
                if (d < best_d) { best_d = d; best = nid; }
            }
            if (best >= 0) m.point_masses.push_back({best, p.mass_kg});
        }
    }

    // Wrist flange constraints (palm bottom face and 4 bolt hole walls).
    int palm_id = comp_by_name.at("palm_frame");
    std::vector<bool> constrained_dof(m.num_dofs(), false);
    double bottom_tol = get_number(wrist_cfg, "bottom_face_tol_mm") * 1e-3;
    double flange_t = get_number(wrist_cfg, "flange_thickness_mm") * 1e-3;
    double hole_r = get_number(wrist_cfg, "bolt_hole_radius_mm") * 1e-3;
    double wall_tol = get_number(wrist_cfg, "bolt_wall_radial_tol_mm") * 1e-3;
    std::vector<std::array<double, 2>> hole_c;
    for (const auto& item : wrist_cfg.at("bolt_hole_centers_mm").items()) {
        auto a = item.items();
        hole_c.push_back({a.at(0).as_double() * 1e-3, a.at(1).as_double() * 1e-3});
    }
    int fixed_nodes = 0, fixed_bottom = 0, fixed_bolts = 0;
    for (int nid : comps[palm_id].nodes) {
        const auto& p = m.nodes[nid];
        bool fix = false;
        bool on_bottom = (p.z <= bottom_tol + 1e-12);
        bool on_bolt = false;
        if (p.z >= -1e-5 && p.z <= flange_t + 0.05e-3) {
            for (const auto& hc : hole_c) {
                double r = std::hypot(p.x - hc[0], p.y - hc[1]);
                if (std::abs(r - hole_r) <= wall_tol) { on_bolt = true; break; }
            }
        }
        if (on_bottom || on_bolt) fix = true;
        if (fix) {
            fixed_nodes++;
            if (on_bottom) fixed_bottom++;
            if (on_bolt) fixed_bolts++;
            for (int d = 0; d < 3; ++d) {
                int dof = m.dof_index(nid, d);
                if (!constrained_dof[dof]) {
                    constrained_dof[dof] = true;
                    m.dirichlet.push_back({nid, d, 0.0});
                }
            }
        }
    }
    std::cout << "Wrist constraints: " << fixed_nodes << " palm nodes fixed ("
              << fixed_bottom << " bottom face, " << fixed_bolts
              << " bolt wall nodes), " << 3 * fixed_nodes << " DOFs" << std::endl;
    if (fixed_nodes == 0) {
        std::cerr << "ERROR: no wrist fixed nodes found\n";
        return 3;
    }

    // Build boundary faces for load selection and later use.
    std::vector<std::vector<int>> comp_faces(n_comp);
    auto faces = build_boundary_faces(m, elem_comp, comp_faces);
    std::cout << "Boundary T6 faces: " << faces.size() << std::endl;

    // ------------------------- ties -------------------------
    // Locked structural couplings use projected multi-node tie MPC.
    // Pin-to-bore joints use rotationally objective directional central ties
    // (radial contact normal + axial retention + soft spin stabilizer).
    std::vector<TieMeta> tie_meta;
    std::vector<DirTie> dir_ties;
    double max_weight_abs = 0.0;
    ProjResult last_proj;
    double pin_tol = get_number(tie_cfg, "pin_bore_tolerance_mm") * 1e-3;
    double pin_k = get_number(tie_cfg, "pin_bore_stiffness_N_per_m");
    double lock_rad = get_number(tie_cfg, "locked_coupling_radius_mm") * 1e-3;
    double lock_k = get_number(tie_cfg, "locked_coupling_stiffness_N_per_m");

    auto find_master_face = [&](int slave, const std::vector<int>& candidate_faces,
                                double max_dist, ProjResult& best,
                                const Vec3& pin_axis, bool pin_filter,
                                const Vec3& pin_center = Vec3{0, 0, 0},
                                double pin_radius = 0.0) {
        best.dist = max_dist;
        best.ok = false;
        int best_face = -1;
        const auto& p = m.nodes[slave];
        for (int fid : candidate_faces) {
            const auto& f = faces[fid];
            if (p.x < f.bmin.x - max_dist || p.x > f.bmax.x + max_dist ||
                p.y < f.bmin.y - max_dist || p.y > f.bmax.y + max_dist ||
                p.z < f.bmin.z - max_dist || p.z > f.bmax.z + max_dist) continue;
            if (pin_filter) {
                // A real cylindrical bore wall has a radial normal perpendicular
                // to the pin axis and faces inward toward the pin node. This
                // rejects nearby flat clearance faces (cheek side walls, slots).
                if (std::abs(f.normal.dot(pin_axis)) > 0.55) continue;
                // All six face nodes of a cylindrical bore patch lie in a narrow
                // radial shell around the pin axis. Flat clearance walls tangent
                // to the pin spread radially away from the pin axis.
                double rmin = 1e30, rmax = -1e30;
                for (int k = 0; k < 6; ++k) {
                    Vec3 rel = node_pos(m, f.n[k]) - pin_center;
                    Vec3 perp = rel - pin_axis * rel.dot(pin_axis);
                    double rr = perp.norm();
                    rmin = std::min(rmin, rr);
                    rmax = std::max(rmax, rr);
                }
                if (rmax > pin_radius + 0.25e-3) continue;
                if (rmin < pin_radius - 0.20e-3) continue;
                if (rmax - rmin > 0.25e-3) continue;
            }
            ProjResult pr = project_to_face(m, f, p);
            if (!pr.ok || pr.dist > max_dist || pr.dist >= best.dist) continue;
            if (pin_filter) {
                Vec3 gap_to_pin = to_vec(p) - pr.point;
                if (f.normal.dot(gap_to_pin) < 0.25 * std::max(pr.dist, 1e-12)) continue;
            }
            // Reject extrapolations from degenerate/thin owner elements whose
            // shape weights explode; try another nearby master face instead.
            if (!compute_extrap_weights(m, f.owner, to_vec(p), pr.w10)) continue;
            pr.wmax = 0.0;
            for (double w : pr.w10) pr.wmax = std::max(pr.wmax, std::abs(w));
            if (pr.wmax > 20.0) continue;
            best = pr;
            best_face = fid;
        }
        return best_face;
    };

    auto add_projected_tie = [&](int slave, int slave_comp_id, int master_face,
                                 int kind, double k) {
        if (master_face < 0) return false;
        const auto& f = faces[master_face];
        const auto& el = m.tet10_elements[f.owner];
        TieConstraint tc;
        tc.slave_node = slave;
        tc.comp = -1;
        tc.k = k;
        for (int i = 0; i < 10; ++i) {
            tc.master_nodes.push_back(el[i]);
            tc.weights.push_back(last_proj.w10[i]);
            max_weight_abs = std::max(max_weight_abs, std::abs(last_proj.w10[i]));
        }
        m.tie_constraints.push_back(tc);
        tie_meta.push_back({slave, slave_comp_id, f.comp, kind, k});
        return true;
    };

    auto add_dir_tie = [&](int slave, int slave_comp_id, int master_face,
                           const ProjResult& pr, int kind, const Vec3& dir, double k) {
        if (master_face < 0) return;
        DirTie dt;
        dt.slave_node = slave;
        dt.slave_comp = slave_comp_id;
        dt.master_comp = faces[master_face].comp;
        dt.kind = kind;
        dt.master_nodes.fill(-1);
        dt.weights.fill(0.0);
        for (int i = 0; i < 6; ++i) {
            dt.master_nodes[i] = faces[master_face].n[i];
            dt.weights[i] = pr.weights[i];
        }
        dt.dir = dir;
        dt.k = k;
        dir_ties.push_back(dt);
    };

    auto pin_axis_of = [&](const Comp& c) {
        Vec3 mean{0, 0, 0};
        for (int nid : c.corner_nodes) mean += node_pos(m, nid);
        mean = mean / static_cast<double>(c.corner_nodes.size());
        double C[3][3] = {};
        for (int nid : c.corner_nodes) {
            Vec3 d = node_pos(m, nid) - mean;
            double dv[3] = {d.x, d.y, d.z};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) C[i][j] += dv[i] * dv[j];
        }
        Vec3 v{1, 0, 0};
        if (std::abs(C[1][0]) + std::abs(C[2][0]) < 1e-12) v = {0, 1, 0};
        for (int it = 0; it < 30; ++it) {
            Vec3 w{C[0][0] * v.x + C[0][1] * v.y + C[0][2] * v.z,
                   C[1][0] * v.x + C[1][1] * v.y + C[1][2] * v.z,
                   C[2][0] * v.x + C[2][1] * v.y + C[2][2] * v.z};
            double n = w.norm();
            if (n < 1e-30) break;
            v = w / n;
        }
        return v;
    };

    // Master candidate faces for pins: all faces not owned by pin components.
    std::vector<int> nonpin_faces;
    for (int fid = 0; fid < static_cast<int>(faces.size()); ++fid) {
        if (!comps[faces[fid].comp].is_pin) nonpin_faces.push_back(fid);
    }
    std::vector<std::set<int>> pin_surface_nodes(n_comp);
    for (const auto& f : faces) {
        if (!comps[f.comp].is_pin) continue;
        for (int k = 0; k < 6; ++k) pin_surface_nodes[f.comp].insert(f.n[k]);
    }
    int total_pin_ties = 0;
    double pin_dist_sum = 0.0, pin_dist_max = 0.0;
    for (const auto& c : comps) {
        if (!c.is_pin) continue;
        Vec3 axis = pin_axis_of(c);
        double pin_radius = 0.0;
        for (int nid : c.corner_nodes) {
            Vec3 rel = node_pos(m, nid) - c.center_m;
            Vec3 perp = rel - axis * rel.dot(axis);
            pin_radius = std::max(pin_radius, perp.norm());
        }
        int ties = 0, skipped = 0;
        for (int nid : pin_surface_nodes[c.id]) {
            ProjResult pr;
            int mf = find_master_face(nid, nonpin_faces, pin_tol, pr, axis, true,
                                      c.center_m, pin_radius);
            last_proj = pr;
            if (mf >= 0 && add_projected_tie(nid, c.id, mf, 0, pin_k)) {
                ties++;
                total_pin_ties++;
                pin_dist_sum += pr.dist;
                pin_dist_max = std::max(pin_dist_max, pr.dist);
            } else {
                skipped++;
            }
        }
        if (ties == 0 || c.name.find("_pins_1") != std::string::npos ||
            c.name.find("index_pins_2") != std::string::npos) {
            std::cout << "  pin " << c.name << ": " << ties << " T10-extrapolated ties, "
                      << skipped << " unlinked nodes" << std::endl;
        }
    }
    // Prune isolated single/few-node pin-body contact patches caused by nearby
    // non-contacting clearance faces. Real cylindrical bore engagements have
    // dozens of tied pin surface nodes.
    {
        std::vector<char> keep(m.tie_constraints.size(), 1);
        std::map<std::pair<int, int>, int> pair_count;
        for (size_t i = 0; i < tie_meta.size(); ++i) {
            if (tie_meta[i].kind == 0)
                pair_count[{tie_meta[i].slave_comp, tie_meta[i].master_comp}]++;
        }
        int removed = 0;
        for (size_t i = 0; i < tie_meta.size(); ++i) {
            if (tie_meta[i].kind != 0) continue;
            if (pair_count[{tie_meta[i].slave_comp, tie_meta[i].master_comp}] < 3) {
                keep[i] = 0;
                removed++;
            }
        }
        if (removed > 0) {
            std::vector<TieConstraint> tc_new;
            std::vector<TieMeta> tm_new;
            for (size_t i = 0; i < m.tie_constraints.size(); ++i) {
                if (!keep[i]) continue;
                tc_new.push_back(std::move(m.tie_constraints[i]));
                tm_new.push_back(tie_meta[i]);
            }
            m.tie_constraints.swap(tc_new);
            tie_meta.swap(tm_new);
            total_pin_ties -= removed;
            std::cout << "Pruned " << removed << " isolated clearance-face pin ties" << std::endl;
        }
    }
    std::cout << "Pin-bore T10-extrapolated ties: " << total_pin_ties
              << " (mean gap " << (total_pin_ties ? pin_dist_sum / total_pin_ties * 1e3 : 0.0)
              << " mm, max " << pin_dist_max * 1e3 << " mm, max |weight| "
              << max_weight_abs << ")" << std::endl;

    auto tie_locked_pair = [&](const std::string& name_a, const std::string& name_b,
                               const std::string& label, double radius = -1.0) {
        int ca = comp_by_name.at(name_a), cb = comp_by_name.at(name_b);
        double rad = (radius > 0.0) ? radius : lock_rad;
        int ties = 0;
        for (int nid : comps[ca].nodes) {
            ProjResult pr;
            int mf = find_master_face(nid, comp_faces[cb], rad, pr, Vec3{1, 0, 0}, false);
            last_proj = pr;
            if (mf >= 0 && add_projected_tie(nid, ca, mf, 1, lock_k)) ties++;
        }
        std::cout << "Locked tie " << label << " (" << name_a << " -> " << name_b
                  << "): " << ties << " projected constraints" << std::endl;
        if (ties < 6) {
            for (int nid : comps[cb].nodes) {
                ProjResult pr;
                int mf = find_master_face(nid, comp_faces[ca], rad, pr, Vec3{1, 0, 0}, false);
                last_proj = pr;
                if (mf >= 0 && add_projected_tie(nid, cb, mf, 1, lock_k)) {
                    tie_meta.back().slave_comp = cb;
                    tie_meta.back().master_comp = ca;
                    ties++;
                }
            }
            std::cout << "  reverse pass raised " << label << " ties to " << ties << std::endl;
        }
    };

    if (true) {
        for (int i = 1; i <= 4; ++i) {
            std::string k = std::to_string(i);
            std::string housing = "actuator_" + k + "_housing";
            std::string collar = "actuator_" + k + "_collar";
            std::string screw = "actuator_" + k + "_screw";
            std::string nut = "actuator_" + k + "_nut";
            std::string rod = "actuator_" + k + "_slider_rod";
            std::string jam = "actuator_" + k + "_jam_nut";
            std::string clevis = "actuator_" + k + "_clevis";
            auto has = [&](const std::string& n) { return comp_by_name.count(n) > 0; };
            if (has(clevis) && has(jam)) tie_locked_pair(clevis, jam, "act" + k + "_clevis_jam");
            if (has(clevis) && has(rod)) tie_locked_pair(clevis, rod, "act" + k + "_clevis_rod");
            if (has(jam) && has(rod)) tie_locked_pair(jam, rod, "act" + k + "_jam_rod");
            if (has(rod) && has(nut)) tie_locked_pair(rod, nut, "act" + k + "_rod_nut");
            if (has(nut) && has(screw)) tie_locked_pair(nut, screw, "act" + k + "_nut_screw");
            if (has(screw) && has(housing)) tie_locked_pair(screw, housing, "act" + k + "_screw_housing", 0.85e-3);
            if (has(collar) && has(housing)) tie_locked_pair(collar, housing, "act" + k + "_collar_housing");
        }
        if (comp_by_name.count("thumb_cmc_housing"))
            tie_locked_pair("thumb_cmc_housing", "palm_frame", "cmc_housing_palm");
        if (comp_by_name.count("thumb_cmc_yoke") && comp_by_name.count("thumb_cmc_housing"))
            tie_locked_pair("thumb_cmc_yoke", "thumb_cmc_housing", "cmc_rotary_lock");
        if (comp_by_name.count("thumb_swivel_lug") && comp_by_name.count("thumb_cmc_yoke"))
            tie_locked_pair("thumb_swivel_lug", "thumb_cmc_yoke", "thumb_lug_yoke_lock");
        if (comp_by_name.count("thumb_pron_collar") && comp_by_name.count("thumb_swivel_lug"))
            tie_locked_pair("thumb_pron_collar", "thumb_swivel_lug", "thumb_pron_journal_lock");
        if (comp_by_name.count("thumb_proximal") && comp_by_name.count("thumb_pron_collar"))
            tie_locked_pair("thumb_proximal", "thumb_pron_collar", "thumb_prox_collar_lock");
    }

    // Connectivity check over component tie graph.
    std::vector<std::vector<int>> adj(n_comp);
    for (const auto& tm : tie_meta) {
        int a = tm.slave_comp, b = tm.master_comp;
        if (a >= 0 && b >= 0 && a != b) {
            adj[a].push_back(b);
            adj[b].push_back(a);
        }
    }
    for (const auto& dt : dir_ties) {
        int a = dt.slave_comp, b = dt.master_comp;
        if (a >= 0 && b >= 0 && a != b) {
            adj[a].push_back(b);
            adj[b].push_back(a);
        }
    }
    std::vector<bool> vis(n_comp, false);
    std::vector<int> stack = {palm_id};
    vis[palm_id] = true;
    while (!stack.empty()) {
        int u = stack.back(); stack.pop_back();
        for (int v : adj[u]) if (!vis[v]) { vis[v] = true; stack.push_back(v); }
    }
    std::vector<std::string> isolated;
    for (const auto& c : comps) if (!vis[c.id]) isolated.push_back(c.name);
    if (!isolated.empty()) {
        std::cerr << "ERROR: disconnected components after ties: ";
        for (const auto& s : isolated) std::cerr << s << " ";
        std::cerr << std::endl;
        return 4;
    }
    std::cout << "Tie graph connected: all " << n_comp << " structural components reachable from palm"
              << std::endl;
    {
        std::vector<int> sc(n_comp, 0);
        for (const auto& tm : tie_meta) {
            sc[tm.slave_comp]++;
            // master element has 10 nodes with weights; count incidence as constraints
            sc[tm.master_comp]++;
        }
        std::vector<std::pair<int, std::string>> mins;
        for (const auto& c : comps) mins.push_back({sc[c.id], c.name});
        std::sort(mins.begin(), mins.end());
        std::cout << "Lowest tie incidence counts:";
        for (int i = 0; i < std::min<int>(15, mins.size()); ++i)
            std::cout << " " << mins[i].second << "=" << mins[i].first;
        std::cout << std::endl;
        for (const auto& c : comps) {
            if (c.is_pin) {
                int n = 0;
                for (const auto& tm : tie_meta) if (tm.slave_comp == c.id) n++;
                if (n < 20) std::cout << "  low-tie pin " << c.name << " ties=" << n << std::endl;
            }
        }
    }

    // ------------------------- modal branch -------------------------
    if (load_case == "modal") {
        auto K_coo = fea::assemble(m, IntegrationType::FULL);
        add_all_dir_ties_matrix(K_coo, m, dir_ties);
        auto K = K_coo.to_csr();
        auto modal = dynamics::modal_analysis(m, K, num_modes, 100, 1e-6);
        std::vector<std::vector<double>> modes = modal.mode_shapes;
        write_modes_bin(out_prefix + "_modes.bin", m, modes);

        json::Value out = json::Value::object();
        out.set("case", json::Value::string("modal_" + pose));
        out.set("pose", json::Value::string(pose));
        out.set("mesh", json::Value::string(mesh_path));
        out.set("nodes", json::Value::number(m.num_nodes()));
        out.set("tet10s", json::Value::number(m.num_tet10s()));
        out.set("dofs", json::Value::number(m.num_dofs()));
        out.set("structural_components", json::Value::number(n_comp));
        std::string comp_mat_name = comp_mat_cfg.at("palm_frame").as_string();
        double rho_bom = base_mats.at(comp_mat_name).rho;
        double min_scale = 1e9, max_scale = 0.0;
        for (const auto& c : comps) {
            double sc = c.cad_volume_m3 / std::max(c.mesh_volume_m3, 1e-18);
            min_scale = std::min(min_scale, sc);
            max_scale = std::max(max_scale, sc);
        }
        out.set("mass_correction_scale_min", json::Value::number(min_scale));
        out.set("mass_correction_scale_max", json::Value::number(max_scale));
        out.set("tie_constraints_pin_bore", json::Value::number(total_pin_ties));
        out.set("tie_constraints_total", json::Value::number(static_cast<double>(m.tie_constraints.size() + dir_ties.size())));
        out.set("wrist_fixed_nodes", json::Value::number(fixed_nodes));
        out.set("wrist_fixed_dofs", json::Value::number(3 * fixed_nodes));
        json::Value freq = json::Value::array();
        for (double f : modal.frequencies_hz) freq.push(json::Value::number(f));
        out.set("frequencies_hz", freq);
        out.set("max_eigen_residual", json::Value::number(modal.max_eigen_residual));

        // mode metrics per component
        json::Value modes_arr = json::Value::array();
        std::vector<std::string> key_names = {
            "palm_frame", "thumb_cmc_yoke", "thumb_cmc_housing",
            "thumb_swivel_lug", "thumb_pron_collar", "thumb_link1",
            "index_distal", "index_middle", "index_proximal",
            "middle_distal", "ring_distal", "pinky_distal", "thumb_distal",
            "actuator_1_housing", "actuator_1_slider_rod"};
        for (int j = 0; j < num_modes; ++j) {
            const auto& phi = modes[j];
            json::Value mo = json::Value::object();
            mo.set("mode", json::Value::number(j + 1));
            mo.set("frequency_hz", json::Value::number(modal.frequencies_hz[j]));
            double global_max = 0.0;
            int global_node = -1;
            json::Value comps_m = json::Value::object();
            for (const auto& c : comps) {
                double max_u = 0.0, sum_u2 = 0.0;
                for (int nid : c.nodes) {
                    double ux = phi[m.dof_index(nid, 0)];
                    double uy = phi[m.dof_index(nid, 1)];
                    double uz = phi[m.dof_index(nid, 2)];
                    double um = std::sqrt(ux * ux + uy * uy + uz * uz);
                    if (um > max_u) max_u = um;
                    sum_u2 += um * um;
                }
                if (max_u > global_max) {
                    global_max = max_u;
                    // find node
                    for (int nid : c.nodes) {
                        double um = std::sqrt(std::pow(phi[m.dof_index(nid, 0)], 2) +
                                              std::pow(phi[m.dof_index(nid, 1)], 2) +
                                              std::pow(phi[m.dof_index(nid, 2)], 2));
                        if (std::abs(um - max_u) < 1e-12) { global_node = nid; break; }
                    }
                }
                double rms = std::sqrt(sum_u2 / std::max<size_t>(1, c.nodes.size()));
                if (std::find(key_names.begin(), key_names.end(), c.name) != key_names.end()) {
                    json::Value cv = json::Value::object();
                    cv.set("max", json::Value::number(max_u));
                    cv.set("rms", json::Value::number(rms));
                    comps_m.set(c.name, cv);
                }
            }
            mo.set("global_max_abs_disp", json::Value::number(global_max));
            if (global_node >= 0) {
                Vec3 p = node_pos(m, global_node) * 1000.0;
                json::Value gp = json::Value::array();
                gp.push(json::Value::number(p.x));
                gp.push(json::Value::number(p.y));
                gp.push(json::Value::number(p.z));
                mo.set("global_max_node_mm", gp);
            }
            mo.set("component_metrics", comps_m);
            modes_arr.push(mo);
        }
        out.set("mode_metrics", modes_arr);
        out.set("modes_bin", json::Value::string(out_prefix + "_modes.bin"));
        std::ofstream js(out_prefix + ".json");
        js << out.dump(true) << std::endl;
        std::cout << "Modal solve complete. Modes written to " << out_prefix << ".json" << std::endl;
        return 0;
    }

    // ------------------------- load selection -------------------------
    auto select_pad_faces = [&](const std::string& distal_name, const Pad& pad) {
        std::vector<int> sel;
        int cid = comp_by_name.at(distal_name);
        for (int fid : comp_faces[cid]) {
            const auto& f = faces[fid];
            double al = f.normal.dot(pad.normal);
            double dp = (f.centroid - pad.inner_center_m).dot(pad.normal);
            double inpl = (f.centroid - pad.inner_center_m - pad.normal * dp).norm();
            if (al > 0.9 && std::abs(dp) < 0.8e-3 && inpl < 13e-3) sel.push_back(fid);
        }
        return sel;
    };

    json::Value load_info = json::Value::object();
    std::vector<std::vector<int>> disp_node_sets;
    std::vector<std::string> disp_set_names;
    std::vector<Pad> disp_pads;
    std::vector<Vec3> disp_normals;
    std::vector<Vec3> disp_load_dir;
    Vec3 lateral_dir{1, 0, 0};
    double grasp_thumb_load = 100.0;
    if (load_case == "pinch") {
        const Pad& p_idx = pads.at("index_pad");
        const Pad& p_th = pads.at("thumb_pad");
        auto f_idx = select_pad_faces("index_distal", p_idx);
        auto f_th = select_pad_faces("thumb_distal", p_th);
        if (f_idx.empty() || f_th.empty()) {
            std::cerr << "ERROR: empty pad face selection\n";
            return 5;
        }
        double a_idx = 0.0, a_th = 0.0;
        for (int f : f_idx) a_idx += faces[f].area;
        for (int f : f_th) a_th += faces[f].area;
        // pull-out direction: global +Z projected into the pad plane
        Vec3 Z{0, 0, 1};
        Vec3 tdir = Z - p_idx.normal * Z.dot(p_idx.normal);
        tdir = tdir / tdir.norm();
        double shear_n = 0.3 * load_n;
        Vec3 shear_vec = tdir * (shear_n / a_idx);
        auto res_idx = apply_traction(m, faces, f_idx, [&](const Vec3&, const Vec3& nf) {
            double p = load_n / a_idx;
            return nf * (-p) + shear_vec;
        });
        Vec3 shear_vec_th = tdir * (shear_n / a_th);
        auto res_th = apply_traction(m, faces, f_th, [&](const Vec3&, const Vec3& nf) {
            double p = load_n / a_th;
            return nf * (-p) + shear_vec_th;
        });
        load_info.set("normal_force_per_pad_N", json::Value::number(load_n));
        load_info.set("shear_force_per_pad_N", json::Value::number(shear_n));
        load_info.set("index_pad_area_mm2", json::Value::number(a_idx * 1e6));
        load_info.set("thumb_pad_area_mm2", json::Value::number(a_th * 1e6));
        load_info.set("index_pad_faces", json::Value::number(res_idx.faces));
        load_info.set("thumb_pad_faces", json::Value::number(res_th.faces));
        load_info.set("index_normal", json::Value::array());
        for (double v : {p_idx.normal.x, p_idx.normal.y, p_idx.normal.z})
            load_info.find("index_normal")->push(json::Value::number(v));
        load_info.set("thumb_normal", json::Value::array());
        for (double v : {p_th.normal.x, p_th.normal.y, p_th.normal.z})
            load_info.find("thumb_normal")->push(json::Value::number(v));
        load_info.set("pullout_dir", json::Value::array());
        for (double v : {tdir.x, tdir.y, tdir.z})
            load_info.find("pullout_dir")->push(json::Value::number(v));
        disp_node_sets.push_back(unique_nodes_of_faces(faces, f_idx));
        disp_set_names.push_back("index_pad");
        disp_pads.push_back(p_idx);
        disp_normals.push_back(p_idx.normal);
        disp_load_dir.push_back(p_idx.normal * -1.0);
        disp_node_sets.push_back(unique_nodes_of_faces(faces, f_th));
        disp_set_names.push_back("thumb_pad");
        disp_pads.push_back(p_th);
        disp_normals.push_back(p_th.normal);
        disp_load_dir.push_back(p_th.normal * -1.0);
    } else if (load_case == "grasp") {
        // load_n = total finger load N; second_param = thumb pad reaction N (or default 50)
        grasp_thumb_load = (second_param > 0.0) ? second_param : 50.0;
        std::vector<std::string> fingers = {"index", "middle", "ring", "pinky"};
        json::Value per_finger = json::Value::object();
        for (const auto& f : fingers) {
            const Pad& p = pads.at(f + "_pad");
            std::vector<int> sel;
            std::vector<int> sel_distal;
            int d_id = comp_by_name.at(f + "_distal");
            int m_id = comp_by_name.at(f + "_middle");
            for (int fid : comp_faces[d_id]) {
                const auto& face = faces[fid];
                if (face.normal.dot(p.normal) > 0.5) {
                    sel.push_back(fid);
                    sel_distal.push_back(fid);
                }
            }
            for (int fid : comp_faces[m_id]) {
                const auto& face = faces[fid];
                if (face.normal.dot(p.normal) > 0.5) sel.push_back(fid);
            }
            if (sel.empty()) { std::cerr << "ERROR: empty grasp faces for " << f << "\n"; return 5; }
            double area = 0.0;
            for (int fid : sel) area += faces[fid].area;
            double force_per_finger = load_n / 4.0;
            double p_pa = force_per_finger / area;
            auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3& nf) {
                return nf * (-p_pa);
            });
            json::Value fi = json::Value::object();
            fi.set("area_mm2", json::Value::number(area * 1e6));
            fi.set("faces", json::Value::number(res.faces));
            fi.set("applied_force_N", json::Value::number(force_per_finger));
            // mean force direction
            Vec3 fd = res.force / std::max(res.force.norm(), 1e-12);
            json::Value fda = json::Value::array();
            fda.push(json::Value::number(fd.x));
            fda.push(json::Value::number(fd.y));
            fda.push(json::Value::number(fd.z));
            fi.set("force_direction", fda);
            per_finger.set(f, fi);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, sel_distal));
            disp_set_names.push_back(f + "_distal_palmar");
            disp_pads.push_back(p);
            disp_normals.push_back(p.normal);
            disp_load_dir.push_back(fd);
        }
        const Pad& p_th = pads.at("thumb_pad");
        auto f_th = select_pad_faces("thumb_distal", p_th);
        double a_th = 0.0;
        for (int fid : f_th) a_th += faces[fid].area;
        auto res_th = apply_traction(m, faces, f_th, [&](const Vec3&, const Vec3& nf) {
            double p = grasp_thumb_load / a_th;
            return nf * (-p);
        });
        json::Value ti = json::Value::object();
        ti.set("area_mm2", json::Value::number(a_th * 1e6));
        ti.set("faces", json::Value::number(res_th.faces));
        ti.set("applied_force_N", json::Value::number(grasp_thumb_load));
        load_info.set("fingers", per_finger);
        load_info.set("thumb_pad", ti);
        disp_node_sets.push_back(unique_nodes_of_faces(faces, f_th));
        disp_set_names.push_back("thumb_pad");
        disp_pads.push_back(p_th);
        disp_normals.push_back(p_th.normal);
        disp_load_dir.push_back(p_th.normal * -1.0);
    } else if (load_case == "lateral") {
        double sign = (second_param >= 0.0) ? 1.0 : -1.0;
        lateral_dir = {sign, 0, 0};
        int d_id = comp_by_name.at("index_distal");
        int m_id = comp_by_name.at("index_middle");
        Vec3 cd{0, 0, 0}, cm{0, 0, 0};
        for (int nid : comps[d_id].corner_nodes) cd += node_pos(m, nid);
        cd = cd / static_cast<double>(comps[d_id].corner_nodes.size());
        for (int nid : comps[m_id].corner_nodes) cm += node_pos(m, nid);
        cm = cm / static_cast<double>(comps[m_id].corner_nodes.size());
        Vec3 axis = cd - cm;
        axis = axis / axis.norm();
        double maxproj = -1e30;
        for (int fid : comp_faces[d_id]) {
            double pr = faces[fid].centroid.dot(axis);
            if (pr > maxproj) maxproj = pr;
        }
        std::vector<int> sel;
        for (int fid : comp_faces[d_id]) {
            if (faces[fid].centroid.dot(axis) >= maxproj - 2.5e-3) sel.push_back(fid);
        }
        if (sel.empty()) { std::cerr << "ERROR: empty lateral tip selection\n"; return 5; }
        double area = 0.0;
        for (int fid : sel) area += faces[fid].area;
        Vec3 F = lateral_dir * load_n;
        Vec3 tr = F / area;
        auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
        load_info.set("load_N", json::Value::number(load_n));
        load_info.set("direction", json::Value::array());
        for (double v : {lateral_dir.x, lateral_dir.y, lateral_dir.z})
            load_info.find("direction")->push(json::Value::number(v));
        load_info.set("tip_area_mm2", json::Value::number(area * 1e6));
        load_info.set("tip_faces", json::Value::number(res.faces));
        disp_node_sets.push_back(unique_nodes_of_faces(faces, sel));
        disp_set_names.push_back("index_fingertip");
        disp_pads.push_back(pads.at("index_pad"));
        disp_normals.push_back(Vec3{0, 0, 1});
        disp_load_dir.push_back(lateral_dir);
    } else if (load_case == "tray_carry") {
        // Open-palm tray/box carry (Pose 1, -Y dorsal direction).
        // load_n = total -Y load (50 N); second_param = palm/thumb load (0 or 20 N).
        double palm_load = (second_param > 0.0) ? second_param : 0.0;
        double finger_total = load_n - palm_load;
        Vec3 dir{0, -1, 0};
        std::vector<std::string> fingers = {"index", "middle", "ring", "pinky"};
        json::Value per_finger = json::Value::object();
        for (const auto& f : fingers) {
            const Pad& p = pads.at(f + "_pad");
            std::vector<int> sel, sel_distal;
            int d_id = comp_by_name.at(f + "_distal");
            int m_id = comp_by_name.at(f + "_middle");
            for (int fid : comp_faces[d_id]) {
                if (faces[fid].normal.dot(p.normal) > 0.5) {
                    sel.push_back(fid);
                    sel_distal.push_back(fid);
                }
            }
            for (int fid : comp_faces[m_id]) {
                if (faces[fid].normal.dot(p.normal) > 0.5) sel.push_back(fid);
            }
            if (sel.empty()) { std::cerr << "ERROR: empty tray_carry faces for " << f << "\n"; return 5; }
            double area = 0.0;
            for (int fid : sel) area += faces[fid].area;
            double f_n = finger_total / 4.0;
            Vec3 tr = dir * (f_n / area);
            auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
            json::Value fi = json::Value::object();
            fi.set("area_mm2", json::Value::number(area * 1e6));
            fi.set("faces", json::Value::number(res.faces));
            fi.set("applied_force_N", json::Value::number(f_n));
            per_finger.set(f, fi);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, sel_distal));
            disp_set_names.push_back(f + "_distal_palmar");
            disp_pads.push_back(p);
            disp_normals.push_back(p.normal);
            disp_load_dir.push_back(dir);
        }
        load_info.set("total_load_N", json::Value::number(load_n));
        load_info.set("palm_load_N", json::Value::number(palm_load));
        load_info.set("fingers", per_finger);
        if (palm_load > 0.0) {
            std::vector<int> psel;
            for (int fid : comp_faces[palm_id]) {
                const auto& fc = faces[fid];
                if (fc.normal.y > 0.7 && fc.centroid.y > 5e-3 &&
                    fc.centroid.z >= 18e-3 && fc.centroid.z <= 75e-3) {
                    psel.push_back(fid);
                }
            }
            if (psel.empty()) { std::cerr << "ERROR: empty palm palmar faces for tray_carry\n"; return 5; }
            double parea = 0.0;
            for (int fid : psel) parea += faces[fid].area;
            Vec3 ptr = dir * (palm_load / parea);
            auto pres = apply_traction(m, faces, psel, [&](const Vec3&, const Vec3&) { return ptr; });
            load_info.set("palm_area_mm2", json::Value::number(parea * 1e6));
            load_info.set("palm_faces", json::Value::number(pres.faces));
        }
    } else if (load_case == "back_snag") {
        // Single-finger backwards snag / wall brace (Pose 1, -Y on index tip).
        Vec3 dir{0, -1, 0};
        const Pad& p_idx = pads.at("index_pad");
        auto sel = select_pad_faces("index_distal", p_idx);
        if (sel.empty()) { std::cerr << "ERROR: empty back_snag faces\n"; return 5; }
        double area = 0.0;
        for (int fid : sel) area += faces[fid].area;
        Vec3 tr = dir * (load_n / area);
        auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
        load_info.set("load_N", json::Value::number(load_n));
        load_info.set("tip_area_mm2", json::Value::number(area * 1e6));
        load_info.set("tip_faces", json::Value::number(res.faces));
        disp_node_sets.push_back(unique_nodes_of_faces(faces, sel));
        disp_set_names.push_back("index_fingertip");
        disp_pads.push_back(p_idx);
        disp_normals.push_back(p_idx.normal);
        disp_load_dir.push_back(dir);
    } else if (load_case == "bag_hook") {
        // Hook-grip bag/duffel carry (Pose 3, +Z across 4 curled middle phalanges).
        // second_param > 0.5 selects 30/35/25/10% weighted distribution; else equal 25%.
        Vec3 dir{0, 0, 1};
        std::vector<std::string> fingers = {"index", "middle", "ring", "pinky"};
        std::vector<double> weights = (second_param > 0.5)
            ? std::vector<double>{0.30, 0.35, 0.25, 0.10}
            : std::vector<double>{0.25, 0.25, 0.25, 0.25};
        json::Value per_finger = json::Value::object();
        for (size_t fi_idx = 0; fi_idx < fingers.size(); ++fi_idx) {
            const auto& f = fingers[fi_idx];
            const Pad& p = pads.at(f + "_pad");
            int m_id = comp_by_name.at(f + "_middle");
            std::vector<int> sel;
            for (int fid : comp_faces[m_id]) {
                if (faces[fid].normal.dot(p.normal) > 0.3) sel.push_back(fid);
            }
            if (sel.empty()) { std::cerr << "ERROR: empty bag_hook faces for " << f << "\n"; return 5; }
            double area = 0.0;
            for (int fid : sel) area += faces[fid].area;
            double f_n = load_n * weights[fi_idx];
            Vec3 tr = dir * (f_n / area);
            auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
            json::Value fj = json::Value::object();
            fj.set("area_mm2", json::Value::number(area * 1e6));
            fj.set("faces", json::Value::number(res.faces));
            fj.set("weight", json::Value::number(weights[fi_idx]));
            fj.set("applied_force_N", json::Value::number(f_n));
            per_finger.set(f, fj);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, sel));
            disp_set_names.push_back(f + "_middle_hook");
            disp_pads.push_back(p);
            disp_normals.push_back(p.normal);
            disp_load_dir.push_back(dir);
        }
        load_info.set("total_load_N", json::Value::number(load_n));
        load_info.set("weighted", json::Value::boolean(second_param > 0.5));
        load_info.set("fingers", per_finger);
    } else if (load_case == "jar_twist") {
        // Jar lid / knob twist (Pose 3, torque load_n in N*m about grasp cylinder X-axis).
        double torque_nm = load_n;
        std::vector<std::string> zone_names = {"index", "middle", "ring", "pinky", "thumb"};
        std::vector<std::vector<int>> zone_faces(5);
        std::vector<Vec3> zone_ctr(5, {0, 0, 0});
        std::vector<double> zone_area(5, 0.0);
        for (int zi = 0; zi < 4; ++zi) {
            const auto& f = zone_names[zi];
            const Pad& p = pads.at(f + "_pad");
            int d_id = comp_by_name.at(f + "_distal");
            int m_id = comp_by_name.at(f + "_middle");
            for (int fid : comp_faces[d_id]) if (faces[fid].normal.dot(p.normal) > 0.5) zone_faces[zi].push_back(fid);
            for (int fid : comp_faces[m_id]) if (faces[fid].normal.dot(p.normal) > 0.5) zone_faces[zi].push_back(fid);
        }
        zone_faces[4] = select_pad_faces("thumb_distal", pads.at("thumb_pad"));
        Vec3 grasp_ctr{0, 0, 0};
        for (int zi = 0; zi < 5; ++zi) {
            if (zone_faces[zi].empty()) { std::cerr << "ERROR: empty jar_twist zone " << zone_names[zi] << "\n"; return 5; }
            for (int fid : zone_faces[zi]) {
                zone_ctr[zi] += faces[fid].centroid * faces[fid].area;
                zone_area[zi] += faces[fid].area;
            }
            zone_ctr[zi] = zone_ctr[zi] / zone_area[zi];
            grasp_ctr += zone_ctr[zi] / 5.0;
        }
        // Tangential unit vectors around +X axis passing through grasp_ctr
        std::vector<Vec3> tvec(5);
        std::vector<double> r_yz(5), arm(5);
        Eigen::MatrixXd A(3, 5);
        for (int zi = 0; zi < 5; ++zi) {
            double ry = zone_ctr[zi].y - grasp_ctr.y;
            double rz = zone_ctr[zi].z - grasp_ctr.z;
            double rn = std::hypot(ry, rz);
            r_yz[zi] = rn;
            tvec[zi] = {0.0, -rz / rn, ry / rn};
            arm[zi] = rn;  // (r x t)_x = rn
            A(0, zi) = tvec[zi].y;
            A(1, zi) = tvec[zi].z;
            A(2, zi) = arm[zi];
        }
        Eigen::Matrix3d AAT = A * A.transpose();
        Eigen::Vector3d rhs_t(0.0, 0.0, torque_nm);
        Eigen::Matrix<double, 5, 1> f_scal = A.transpose() * AAT.ldlt().solve(rhs_t);
        json::Value zones_j = json::Value::object();
        double net_torque_x = 0.0;
        for (int zi = 0; zi < 5; ++zi) {
            Vec3 Fz = tvec[zi] * f_scal(zi);
            Vec3 tr = Fz / zone_area[zi];
            auto res = apply_traction(m, faces, zone_faces[zi], [&](const Vec3&, const Vec3&) { return tr; });
            net_torque_x += (zone_ctr[zi].y - grasp_ctr.y) * res.force.z - (zone_ctr[zi].z - grasp_ctr.z) * res.force.y;
            json::Value zj = json::Value::object();
            zj.set("area_mm2", json::Value::number(zone_area[zi] * 1e6));
            zj.set("tangential_force_N", json::Value::number(f_scal(zi)));
            zj.set("lever_arm_mm", json::Value::number(arm[zi] * 1e3));
            zones_j.set(zone_names[zi], zj);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, zone_faces[zi]));
            disp_set_names.push_back(zone_names[zi] + "_zone");
            disp_pads.push_back(pads.at(zone_names[zi] + "_pad"));
            disp_normals.push_back(pads.at(zone_names[zi] + "_pad").normal);
            disp_load_dir.push_back(tvec[zi]);
        }
        load_info.set("target_torque_Nm", json::Value::number(torque_nm));
        load_info.set("applied_torque_x_Nm", json::Value::number(net_torque_x));
        put_vec(load_info, "grasp_centroid_mm", grasp_ctr, 1000.0);
        load_info.set("zones", zones_j);
    } else if (load_case == "axial_poke") {
        // Axial poke (Pose 1, -Z proximal compression on extended index tip).
        Vec3 dir{0, 0, -1};
        int d_id = comp_by_name.at("index_distal");
        int m_id = comp_by_name.at("index_middle");
        Vec3 cd{0, 0, 0}, cm{0, 0, 0};
        for (int nid : comps[d_id].corner_nodes) cd += node_pos(m, nid);
        cd = cd / static_cast<double>(comps[d_id].corner_nodes.size());
        for (int nid : comps[m_id].corner_nodes) cm += node_pos(m, nid);
        cm = cm / static_cast<double>(comps[m_id].corner_nodes.size());
        Vec3 axis = (cd - cm) / (cd - cm).norm();
        double maxproj = -1e30;
        for (int fid : comp_faces[d_id]) maxproj = std::max(maxproj, faces[fid].centroid.dot(axis));
        std::vector<int> sel;
        for (int fid : comp_faces[d_id]) if (faces[fid].centroid.dot(axis) >= maxproj - 2.5e-3) sel.push_back(fid);
        if (sel.empty()) { std::cerr << "ERROR: empty axial_poke tip faces\n"; return 5; }
        double area = 0.0;
        for (int fid : sel) area += faces[fid].area;
        Vec3 tr = dir * (load_n / area);
        auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
        load_info.set("load_N", json::Value::number(load_n));
        load_info.set("tip_area_mm2", json::Value::number(area * 1e6));
        load_info.set("tip_faces", json::Value::number(res.faces));
        disp_node_sets.push_back(unique_nodes_of_faces(faces, sel));
        disp_set_names.push_back("index_fingertip");
        disp_pads.push_back(pads.at("index_pad"));
        disp_normals.push_back(Vec3{0, 0, 1});
        disp_load_dir.push_back(dir);
    } else if (load_case == "key_pinch") {
        // Lateral key/card pinch (Pose 2, 30 N opposing between thumb_pad and index_middle -X face).
        int m_id = comp_by_name.at("index_middle");
        Vec3 cm = comps[m_id].center_m;
        std::vector<int> sel_idx;
        Vec3 n_rad{0, 0, 0};
        double a_idx = 0.0;
        for (int fid : comp_faces[m_id]) {
            const auto& fc = faces[fid];
            if (fc.centroid.x < cm.x - 2.0e-3 && fc.normal.x < -0.7) {
                sel_idx.push_back(fid);
                n_rad += fc.normal * fc.area;
                a_idx += fc.area;
            }
        }
        if (sel_idx.empty()) { std::cerr << "ERROR: empty key_pinch index_middle -X faces\n"; return 5; }
        n_rad = n_rad / n_rad.norm();
        const Pad& p_th = pads.at("thumb_pad");
        auto sel_th = select_pad_faces("thumb_distal", p_th);
        if (sel_th.empty()) { std::cerr << "ERROR: empty key_pinch thumb_pad faces\n"; return 5; }
        double a_th = 0.0;
        for (int fid : sel_th) a_th += faces[fid].area;
        // Opposing equal-and-opposite normal forces along n_rad (index pushed +X, thumb pushed -X)
        Vec3 tr_idx = n_rad * (-load_n / a_idx);
        Vec3 tr_th = n_rad * (load_n / a_th);
        auto res_idx = apply_traction(m, faces, sel_idx, [&](const Vec3&, const Vec3&) { return tr_idx; });
        auto res_th = apply_traction(m, faces, sel_th, [&](const Vec3&, const Vec3&) { return tr_th; });
        load_info.set("load_N", json::Value::number(load_n));
        load_info.set("index_middle_radial_area_mm2", json::Value::number(a_idx * 1e6));
        load_info.set("thumb_pad_area_mm2", json::Value::number(a_th * 1e6));
        load_info.set("index_middle_faces", json::Value::number(res_idx.faces));
        load_info.set("thumb_pad_faces", json::Value::number(res_th.faces));
        put_vec(load_info, "radial_normal", n_rad);
        disp_node_sets.push_back(unique_nodes_of_faces(faces, sel_idx));
        disp_set_names.push_back("index_middle_radial");
        disp_pads.push_back(pads.at("index_pad"));
        disp_normals.push_back(n_rad);
        disp_load_dir.push_back(n_rad * -1.0);
        disp_node_sets.push_back(unique_nodes_of_faces(faces, sel_th));
        disp_set_names.push_back("thumb_pad");
        disp_pads.push_back(p_th);
        disp_normals.push_back(n_rad * -1.0);
        disp_load_dir.push_back(n_rad);
    } else if (load_case == "bar_hang") {
        // Overhead Bar Hang / Dynamic Bar Catch (Pose 3, -Z on inner palmar
        // surfaces of the four curled middle/distal phalanges).
        Vec3 dir{0, 0, -1};
        std::vector<std::string> fingers = {"index", "middle", "ring", "pinky"};
        std::vector<double> w = (second_param > 0.5)
            ? std::vector<double>{0.25, 0.25, 0.25, 0.25}
            : std::vector<double>{0.30, 0.35, 0.25, 0.10};
        json::Value per = json::Value::object();
        for (size_t fi = 0; fi < fingers.size(); ++fi) {
            const auto& f = fingers[fi];
            const Pad& p = pads.at(f + "_pad");
            int d_id = comp_by_name.at(f + "_distal");
            int m_id = comp_by_name.at(f + "_middle");
            std::vector<int> sel, sel_distal;
            for (int fid : comp_faces[d_id]) {
                if (faces[fid].normal.dot(p.normal) > 0.3) { sel.push_back(fid); sel_distal.push_back(fid); }
            }
            for (int fid : comp_faces[m_id]) {
                if (faces[fid].normal.dot(p.normal) > 0.3) sel.push_back(fid);
            }
            if (sel.empty()) { std::cerr << "ERROR: empty bar_hang faces for " << f << "\n"; return 5; }
            double area = 0.0;
            for (int fid : sel) area += faces[fid].area;
            double f_n = load_n * w[fi];
            Vec3 tr = dir * (f_n / area);
            auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
            json::Value fj = json::Value::object();
            fj.set("area_mm2", json::Value::number(area * 1e6));
            fj.set("faces", json::Value::number(res.faces));
            fj.set("weight", json::Value::number(w[fi]));
            fj.set("applied_force_N", json::Value::number(f_n));
            per.set(f, fj);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, sel));
            disp_set_names.push_back(f + "_bar_contact");
            disp_pads.push_back(p);
            disp_normals.push_back(p.normal);
            disp_load_dir.push_back(dir);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, sel_distal));
            disp_set_names.push_back(f + "_distal_palmar");
            disp_pads.push_back(p);
            disp_normals.push_back(p.normal);
            disp_load_dir.push_back(dir);
        }
        load_info.set("total_load_N", json::Value::number(load_n));
        load_info.set("weighted", json::Value::boolean(second_param <= 0.5));
        load_info.set("fingers", per);
    } else if (load_case == "wall_brace") {
        // Flat-Palm Wall Brace (Pose 1, -Y on palmar palm bridge and proximal bases).
        Vec3 dir{0, -1, 0};
        double palm_load = (second_param > 0.0) ? second_param : 0.6 * load_n;
        double prox_total = load_n - palm_load;
        std::vector<int> psel;
        for (int fid : comp_faces[palm_id]) {
            const auto& fc = faces[fid];
            if (fc.normal.y > 0.7 &&
                fc.centroid.z >= 60e-3 && fc.centroid.z <= 90e-3) {
                psel.push_back(fid);
            }
        }
        if (psel.empty()) { std::cerr << "ERROR: empty wall_brace palm faces\n"; return 5; }
        double parea = 0.0;
        for (int fid : psel) parea += faces[fid].area;
        Vec3 ptr = dir * (palm_load / parea);
        auto pres = apply_traction(m, faces, psel, [&](const Vec3&, const Vec3&) { return ptr; });
        load_info.set("total_load_N", json::Value::number(load_n));
        load_info.set("palm_load_N", json::Value::number(palm_load));
        load_info.set("palm_area_mm2", json::Value::number(parea * 1e6));
        load_info.set("palm_faces", json::Value::number(pres.faces));
        disp_node_sets.push_back(unique_nodes_of_faces(faces, psel));
        disp_set_names.push_back("palm_bridge");
        disp_pads.push_back(pads.at("index_pad"));
        disp_normals.push_back(Vec3{0, 1, 0});
        disp_load_dir.push_back(dir);
        std::vector<std::string> fingers = {"index", "middle", "ring", "pinky"};
        json::Value per = json::Value::object();
        for (const auto& f : fingers) {
            int cid = comp_by_name.at(f + "_proximal");
            double zmin = 1e9, zmax = -1e9;
            for (int nid : comps[cid].corner_nodes) {
                zmin = std::min(zmin, m.nodes[nid].z);
                zmax = std::max(zmax, m.nodes[nid].z);
            }
            double zcut = zmin + 0.30 * (zmax - zmin);
            std::vector<int> sel;
            for (int fid : comp_faces[cid]) {
                const auto& fc = faces[fid];
                if (fc.normal.y > 0.5 && fc.centroid.z <= zcut) sel.push_back(fid);
            }
            if (sel.empty()) {
                for (int fid : comp_faces[cid]) {
                    if (faces[fid].normal.y > 0.5 && faces[fid].centroid.z <= zmin + 0.45 * (zmax - zmin)) sel.push_back(fid);
                }
            }
            if (sel.empty()) { std::cerr << "ERROR: empty wall_brace proximal faces for " << f << "\n"; return 5; }
            double area = 0.0;
            for (int fid : sel) area += faces[fid].area;
            double f_n = prox_total / 4.0;
            Vec3 tr = dir * (f_n / area);
            auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
            json::Value fj = json::Value::object();
            fj.set("area_mm2", json::Value::number(area * 1e6));
            fj.set("faces", json::Value::number(res.faces));
            fj.set("applied_force_N", json::Value::number(f_n));
            per.set(f, fj);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, sel));
            disp_set_names.push_back(f + "_proximal_base");
            disp_pads.push_back(pads.at(f + "_pad"));
            disp_normals.push_back(Vec3{0, 1, 0});
            disp_load_dir.push_back(dir);
        }
        load_info.set("proximal_load_total_N", json::Value::number(prox_total));
        load_info.set("fingers", per);
    } else if (load_case == "crate_push") {
        // Sideways Crate Push (Pose 3, +X on radial side faces of four fingers).
        Vec3 dir{1, 0, 0};
        std::vector<std::string> fingers = {"index", "middle", "ring", "pinky"};
        json::Value per = json::Value::object();
        for (const auto& f : fingers) {
            std::vector<int> sel, sel_distal;
            for (const auto& part : {"proximal", "middle", "distal"}) {
                int cid = comp_by_name.at(f + "_" + part);
                for (int fid : comp_faces[cid]) {
                    const auto& fc = faces[fid];
                    if (fc.normal.x < -0.5) {
                        sel.push_back(fid);
                        if (std::string(part) == "distal") sel_distal.push_back(fid);
                    }
                }
            }
            if (sel.empty()) { std::cerr << "ERROR: empty crate_push faces for " << f << "\n"; return 5; }
            double area = 0.0;
            for (int fid : sel) area += faces[fid].area;
            double f_n = load_n / 4.0;
            Vec3 tr = dir * (f_n / area);
            auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
            json::Value fj = json::Value::object();
            fj.set("area_mm2", json::Value::number(area * 1e6));
            fj.set("faces", json::Value::number(res.faces));
            fj.set("applied_force_N", json::Value::number(f_n));
            per.set(f, fj);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, sel_distal.empty() ? sel : sel_distal));
            disp_set_names.push_back(f + "_lateral_side");
            disp_pads.push_back(pads.at(f + "_pad"));
            disp_normals.push_back(Vec3{-1, 0, 0});
            disp_load_dir.push_back(dir);
        }
        load_info.set("total_load_N", json::Value::number(load_n));
        load_info.set("per_finger_N", json::Value::number(load_n / 4.0));
        load_info.set("fingers", per);
    } else if (load_case == "wrench_twist") {
        // Valve Wrench Twist (Pose 3, pure forearm Z-axis torsional couple).
        double torque_nm = load_n;
        std::vector<std::string> zone_names = {"index", "middle", "ring", "pinky", "thumb"};
        std::vector<std::vector<int>> zone_faces(5);
        std::vector<Vec3> zone_ctr(5, {0, 0, 0});
        std::vector<double> zone_area(5, 0.0);
        for (int zi = 0; zi < 4; ++zi) {
            const auto& f = zone_names[zi];
            const Pad& p = pads.at(f + "_pad");
            int d_id = comp_by_name.at(f + "_distal");
            int m_id = comp_by_name.at(f + "_middle");
            for (int fid : comp_faces[d_id]) if (faces[fid].normal.dot(p.normal) > 0.3) zone_faces[zi].push_back(fid);
            for (int fid : comp_faces[m_id]) if (faces[fid].normal.dot(p.normal) > 0.3) zone_faces[zi].push_back(fid);
        }
        zone_faces[4] = select_pad_faces("thumb_distal", pads.at("thumb_pad"));
        for (int zi = 0; zi < 5; ++zi) {
            if (zone_faces[zi].empty()) { std::cerr << "ERROR: empty wrench_twist zone " << zone_names[zi] << "\n"; return 5; }
            for (int fid : zone_faces[zi]) {
                zone_ctr[zi] += faces[fid].centroid * faces[fid].area;
                zone_area[zi] += faces[fid].area;
            }
            zone_ctr[zi] = zone_ctr[zi] / zone_area[zi];
        }
        // Minimum-norm in-plane contact force distribution: 2 DOF per zone,
        // 5 equilibrium rows (Fx, Fy, Mx, My, Mz) for a pure Z-axis couple.
        std::vector<Vec3> e1(5), e2(5), tvec(5);
        std::vector<double> arm(5);
        Eigen::MatrixXd A = Eigen::MatrixXd::Zero(5, 10);
        for (int zi = 0; zi < 5; ++zi) {
            double cx = zone_ctr[zi].x, cy = zone_ctr[zi].y, cz = zone_ctr[zi].z;
            double rn = std::hypot(cx, cy);
            arm[zi] = rn;
            e1[zi] = {cx / rn, cy / rn, 0.0};
            e2[zi] = {-cy / rn, cx / rn, 0.0};
            tvec[zi] = e2[zi];
            for (int d = 0; d < 2; ++d) {
                Vec3 u = (d == 0) ? e1[zi] : e2[zi];
                int col = 2 * zi + d;
                A(0, col) = u.x;
                A(1, col) = u.y;
                A(2, col) = -cz * u.y;
                A(3, col) = cz * u.x;
                A(4, col) = cx * u.y - cy * u.x;
            }
        }
        Eigen::Matrix<double, 5, 1> rhs;
        rhs << 0.0, 0.0, 0.0, 0.0, torque_nm;
        Eigen::MatrixXd AAT = A * A.transpose();
        Eigen::VectorXd f10 = A.transpose() * AAT.ldlt().solve(rhs);
        json::Value zones_j = json::Value::object();
        double net_torque_z = 0.0;
        double net_force_norm = 0.0;
        Vec3 net_f{0, 0, 0};
        for (int zi = 0; zi < 5; ++zi) {
            Vec3 Fz = e1[zi] * f10(2 * zi) + e2[zi] * f10(2 * zi + 1);
            Vec3 tr = Fz / zone_area[zi];
            auto res = apply_traction(m, faces, zone_faces[zi], [&](const Vec3&, const Vec3&) { return tr; });
            net_torque_z += zone_ctr[zi].x * res.force.y - zone_ctr[zi].y * res.force.x;
            net_f += res.force;
            json::Value zj = json::Value::object();
            zj.set("area_mm2", json::Value::number(zone_area[zi] * 1e6));
            zj.set("in_plane_force_N", json::Value::number(Fz.norm()));
            zj.set("radial_force_N", json::Value::number(f10(2 * zi)));
            zj.set("tangential_force_N", json::Value::number(f10(2 * zi + 1)));
            zj.set("lever_arm_mm", json::Value::number(arm[zi] * 1e3));
            zones_j.set(zone_names[zi], zj);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, zone_faces[zi]));
            disp_set_names.push_back(zone_names[zi] + "_zone");
            disp_pads.push_back(pads.at(zone_names[zi] + "_pad"));
            disp_normals.push_back(pads.at(zone_names[zi] + "_pad").normal);
            disp_load_dir.push_back(Fz / std::max(Fz.norm(), 1e-12));
        }
        net_force_norm = net_f.norm();
        load_info.set("target_torque_Nm", json::Value::number(torque_nm));
        load_info.set("applied_torque_z_Nm", json::Value::number(net_torque_z));
        load_info.set("applied_net_force_N", json::Value::number(net_force_norm));
        load_info.set("zones", zones_j);
    } else if (load_case == "pipe_clamp") {
        // Power-Tool Pipe Clamp (Pose 3, opposing radial clamp: fingers vs thumb).
        std::vector<std::string> zone_names = {"index", "middle", "ring", "pinky", "thumb"};
        std::vector<std::vector<int>> zone_faces(5);
        std::vector<Vec3> zone_ctr(5, {0, 0, 0});
        std::vector<double> zone_area(5, 0.0);
        for (int zi = 0; zi < 4; ++zi) {
            const auto& f = zone_names[zi];
            const Pad& p = pads.at(f + "_pad");
            int d_id = comp_by_name.at(f + "_distal");
            int m_id = comp_by_name.at(f + "_middle");
            for (int fid : comp_faces[d_id]) if (faces[fid].normal.dot(p.normal) > 0.3) zone_faces[zi].push_back(fid);
            for (int fid : comp_faces[m_id]) if (faces[fid].normal.dot(p.normal) > 0.3) zone_faces[zi].push_back(fid);
        }
        zone_faces[4] = select_pad_faces("thumb_distal", pads.at("thumb_pad"));
        Vec3 grasp_ctr{0, 0, 0};
        double area_sum = 0.0;
        for (int zi = 0; zi < 5; ++zi) {
            if (zone_faces[zi].empty()) { std::cerr << "ERROR: empty pipe_clamp zone " << zone_names[zi] << "\n"; return 5; }
            for (int fid : zone_faces[zi]) {
                zone_ctr[zi] += faces[fid].centroid * faces[fid].area;
                zone_area[zi] += faces[fid].area;
            }
            zone_ctr[zi] = zone_ctr[zi] / zone_area[zi];
            grasp_ctr += zone_ctr[zi] * zone_area[zi];
            area_sum += zone_area[zi];
        }
        grasp_ctr = grasp_ctr / area_sum;
        // Balanced clamp axis from finger centroid to thumb centroid.
        Vec3 finger_ctr{0, 0, 0};
        double finger_area = 0.0;
        for (int zi = 0; zi < 4; ++zi) {
            finger_ctr += zone_ctr[zi] * zone_area[zi];
            finger_area += zone_area[zi];
        }
        finger_ctr = finger_ctr / finger_area;
        Vec3 axis_clamp = zone_ctr[4] - finger_ctr;
        axis_clamp = axis_clamp / axis_clamp.norm();
        json::Value zones_j = json::Value::object();
        for (int zi = 0; zi < 5; ++zi) {
            Vec3 out = (zi < 4) ? (axis_clamp * -1.0) : axis_clamp;
            double f_n = (zi < 4) ? (load_n / 4.0) : load_n;
            Vec3 tr = out * (f_n / zone_area[zi]);
            auto res = apply_traction(m, faces, zone_faces[zi], [&](const Vec3&, const Vec3&) { return tr; });
            json::Value zj = json::Value::object();
            zj.set("area_mm2", json::Value::number(zone_area[zi] * 1e6));
            zj.set("applied_force_N", json::Value::number(f_n));
            put_vec(zj, "direction", out);
            zones_j.set(zone_names[zi], zj);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, zone_faces[zi]));
            disp_set_names.push_back(zone_names[zi] + "_clamp_zone");
            disp_pads.push_back(pads.at(zone_names[zi] + "_pad"));
            disp_normals.push_back(pads.at(zone_names[zi] + "_pad").normal);
            disp_load_dir.push_back(out);
        }
        put_vec(load_info, "clamp_axis", axis_clamp);
        load_info.set("total_load_N", json::Value::number(load_n));
        put_vec(load_info, "grasp_centroid_mm", grasp_ctr, 1000.0);
        load_info.set("zones", zones_j);
    } else if (load_case == "pinch_normal") {
        // Bracket Precision Pinch (Pose 2, pure opposing normal pinch force).
        const Pad& p_idx = pads.at("index_pad");
        const Pad& p_th = pads.at("thumb_pad");
        auto f_idx = select_pad_faces("index_distal", p_idx);
        auto f_th = select_pad_faces("thumb_distal", p_th);
        if (f_idx.empty() || f_th.empty()) { std::cerr << "ERROR: empty pinch_normal faces\n"; return 5; }
        double a_idx = 0.0, a_th = 0.0;
        for (int f : f_idx) a_idx += faces[f].area;
        for (int f : f_th) a_th += faces[f].area;
        auto res_idx = apply_traction(m, faces, f_idx, [&](const Vec3&, const Vec3& nf) {
            return nf * (-load_n / a_idx);
        });
        auto res_th = apply_traction(m, faces, f_th, [&](const Vec3&, const Vec3& nf) {
            return nf * (-load_n / a_th);
        });
        load_info.set("normal_force_per_pad_N", json::Value::number(load_n));
        load_info.set("index_pad_area_mm2", json::Value::number(a_idx * 1e6));
        load_info.set("thumb_pad_area_mm2", json::Value::number(a_th * 1e6));
        load_info.set("index_pad_faces", json::Value::number(res_idx.faces));
        load_info.set("thumb_pad_faces", json::Value::number(res_th.faces));
        disp_node_sets.push_back(unique_nodes_of_faces(faces, f_idx));
        disp_set_names.push_back("index_pad");
        disp_pads.push_back(p_idx);
        disp_normals.push_back(p_idx.normal);
        disp_load_dir.push_back(p_idx.normal * -1.0);
        disp_node_sets.push_back(unique_nodes_of_faces(faces, f_th));
        disp_set_names.push_back("thumb_pad");
        disp_pads.push_back(p_th);
        disp_normals.push_back(p_th.normal);
        disp_load_dir.push_back(p_th.normal * -1.0);
    } else if (load_case == "thumb_press") {
        // Thumb Clip-Press Overload (Pose 4, -Y/-Z on upright thumb dome).
        Vec3 dir{0.0, -0.7071067811865476, -0.7071067811865476};
        int d_id = comp_by_name.at("thumb_distal");
        int p_id = comp_by_name.at("thumb_proximal");
        Vec3 cd{0, 0, 0}, cp{0, 0, 0};
        for (int nid : comps[d_id].corner_nodes) cd += node_pos(m, nid);
        cd = cd / static_cast<double>(comps[d_id].corner_nodes.size());
        for (int nid : comps[p_id].corner_nodes) cp += node_pos(m, nid);
        cp = cp / static_cast<double>(comps[p_id].corner_nodes.size());
        Vec3 axis = (cd - cp) / (cd - cp).norm();
        double maxproj = -1e30;
        for (int fid : comp_faces[d_id]) maxproj = std::max(maxproj, faces[fid].centroid.dot(axis));
        std::vector<int> sel;
        for (int fid : comp_faces[d_id]) if (faces[fid].centroid.dot(axis) >= maxproj - 3.0e-3) sel.push_back(fid);
        if (sel.empty()) { std::cerr << "ERROR: empty thumb_press tip faces\n"; return 5; }
        double area = 0.0;
        for (int fid : sel) area += faces[fid].area;
        Vec3 tr = dir * (load_n / area);
        auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
        load_info.set("load_N", json::Value::number(load_n));
        load_info.set("tip_area_mm2", json::Value::number(area * 1e6));
        load_info.set("tip_faces", json::Value::number(res.faces));
        put_vec(load_info, "direction", dir);
        disp_node_sets.push_back(unique_nodes_of_faces(faces, sel));
        disp_set_names.push_back("thumb_tip");
        disp_pads.push_back(pads.at("thumb_pad"));
        disp_normals.push_back(pads.at("thumb_pad").normal);
        disp_load_dir.push_back(dir);
    } else if (load_case == "rack_bump") {
        // Closed-Fist Rack Bump (Pose 3, +Y/-Z on dorsal faces of curled knuckles).
        Vec3 dir{0.0, 0.6, -0.8};
        dir = dir / dir.norm();
        std::vector<std::string> fingers = {"index", "middle", "ring", "pinky"};
        json::Value per = json::Value::object();
        for (const auto& f : fingers) {
            int p_id = comp_by_name.at(f + "_proximal");
            int m_id = comp_by_name.at(f + "_middle");
            std::vector<int> sel;
            for (int fid : comp_faces[p_id]) {
                const auto& fc = faces[fid];
                if (fc.normal.z > 0.5 && fc.centroid.z > 0.085) sel.push_back(fid);
            }
            for (int fid : comp_faces[m_id]) {
                const auto& fc = faces[fid];
                if (fc.normal.y > 0.5 && fc.centroid.z > 0.075) sel.push_back(fid);
            }
            if (sel.empty()) { std::cerr << "ERROR: empty rack_bump faces for " << f << "\n"; return 5; }
            double area = 0.0;
            for (int fid : sel) area += faces[fid].area;
            double f_n = load_n / 4.0;
            Vec3 tr = dir * (f_n / area);
            auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
            json::Value fj = json::Value::object();
            fj.set("area_mm2", json::Value::number(area * 1e6));
            fj.set("faces", json::Value::number(res.faces));
            fj.set("applied_force_N", json::Value::number(f_n));
            per.set(f, fj);
            disp_node_sets.push_back(unique_nodes_of_faces(faces, sel));
            disp_set_names.push_back(f + "_knuckle");
            disp_pads.push_back(pads.at(f + "_pad"));
            disp_normals.push_back(Vec3{0, -1, 0});
            disp_load_dir.push_back(dir);
        }
        load_info.set("total_load_N", json::Value::number(load_n));
        load_info.set("per_finger_N", json::Value::number(load_n / 4.0));
        put_vec(load_info, "direction", dir);
        load_info.set("fingers", per);
    } else if (load_case == "pinky_catch") {
        // Pinky Ulnar Bin Catch (Pose 1, +/-X sideways snag on pinky distal tip).
        double sign = (second_param >= 0.0) ? 1.0 : -1.0;
        Vec3 dir{sign, 0, 0};
        int d_id = comp_by_name.at("pinky_distal");
        int m_id = comp_by_name.at("pinky_middle");
        Vec3 cd{0, 0, 0}, cm{0, 0, 0};
        for (int nid : comps[d_id].corner_nodes) cd += node_pos(m, nid);
        cd = cd / static_cast<double>(comps[d_id].corner_nodes.size());
        for (int nid : comps[m_id].corner_nodes) cm += node_pos(m, nid);
        cm = cm / static_cast<double>(comps[m_id].corner_nodes.size());
        Vec3 axis = (cd - cm) / (cd - cm).norm();
        double maxproj = -1e30;
        for (int fid : comp_faces[d_id]) maxproj = std::max(maxproj, faces[fid].centroid.dot(axis));
        std::vector<int> sel;
        for (int fid : comp_faces[d_id]) if (faces[fid].centroid.dot(axis) >= maxproj - 2.5e-3) sel.push_back(fid);
        if (sel.empty()) { std::cerr << "ERROR: empty pinky_catch tip faces\n"; return 5; }
        double area = 0.0;
        for (int fid : sel) area += faces[fid].area;
        Vec3 tr = dir * (load_n / area);
        auto res = apply_traction(m, faces, sel, [&](const Vec3&, const Vec3&) { return tr; });
        load_info.set("load_N", json::Value::number(load_n));
        load_info.set("direction_sign", json::Value::number(sign));
        load_info.set("tip_area_mm2", json::Value::number(area * 1e6));
        load_info.set("tip_faces", json::Value::number(res.faces));
        put_vec(load_info, "direction", dir);
        disp_node_sets.push_back(unique_nodes_of_faces(faces, sel));
        disp_set_names.push_back("pinky_fingertip");
        disp_pads.push_back(pads.at("pinky_pad"));
        disp_normals.push_back(Vec3{0, 1, 0});
        disp_load_dir.push_back(dir);
    } else {
        std::cerr << "Unknown case: " << load_case << "\n";
        return 2;
    }

    // Record applied force from nodal RHS for consistency.
    Vec3 f_sum{0, 0, 0};
    for (const auto& bc : m.neumann) {
        if (bc.dof == 0) f_sum.x += bc.value;
        if (bc.dof == 1) f_sum.y += bc.value;
        if (bc.dof == 2) f_sum.z += bc.value;
    }
    json::Value fvec = json::Value::array();
    fvec.push(json::Value::number(f_sum.x));
    fvec.push(json::Value::number(f_sum.y));
    fvec.push(json::Value::number(f_sum.z));
    load_info.set("nodal_applied_force_N", fvec);
    std::cout << "Applied nodal force: [" << f_sum.x << ", " << f_sum.y << ", "
              << f_sum.z << "] N" << std::endl;

    // ------------------------- static solve -------------------------
    auto t_solve0 = std::chrono::high_resolution_clock::now();
    auto K_coo = fea::assemble(m, IntegrationType::FULL);
    add_all_dir_ties_matrix(K_coo, m, dir_ties);
    auto K_csr = K_coo.to_csr();
    auto rhs = fea::build_rhs(m);
    auto rhs_orig = rhs;
    fea::apply_dirichlet_elimination(K_csr, rhs, m);
    std::cout << "Assembled CSR " << K_csr.nrows << " DOFs, "
              << K_csr.values.size() << " nonzeros" << std::endl;
    std::vector<double> u = solve_eigen_ldlt(K_csr, rhs);
    {
        std::vector<double> Ku(K_coo.nrows, 0.0);
        for (size_t k = 0; k < K_coo.val.size(); ++k) {
            Ku[K_coo.row[k]] += K_coo.val[k] * u[K_coo.col[k]];
        }
        double max_res = 0.0, norm_res2 = 0.0, norm_f2 = 0.0;
        int worst_dof = -1;
        for (int i = 0; i < K_coo.nrows; ++i) {
            if (constrained_dof[i]) continue;
            double r = Ku[i] - rhs_orig[i];
            if (std::abs(r) > max_res) { max_res = std::abs(r); worst_dof = i; }
            norm_res2 += r * r;
            norm_f2 += rhs_orig[i] * rhs_orig[i];
        }
        std::cout << "Linear system check: max free residual=" << max_res
                  << " N, relative=" << std::sqrt(norm_res2) / std::max(std::sqrt(norm_f2), 1e-30)
                  << ", worst_dof=" << worst_dof;
        if (worst_dof >= 0) {
            int wn = worst_dof / 3;
            std::cout << " (node " << wn << ", comp "
                      << (node_comp[wn] >= 0 ? comps[node_comp[wn]].name : "?") << ")";
        }
        std::cout << std::endl;
    }
    auto t_solve1 = std::chrono::high_resolution_clock::now();
    double solve_time_s = std::chrono::duration<double>(t_solve1 - t_solve0).count();
    std::cout << "Direct sparse LDLT solve time=" << solve_time_s << " s" << std::endl;
    auto stresses = postprocess::compute_all_stresses(m, u);

    Equilibrium eq = compute_equilibrium(m, u, dir_ties, constrained_dof);
    std::cout << std::setprecision(6) << "Equilibrium: applied |F|=" << eq.applied_force_norm
              << " N, |M|=" << eq.applied_moment_norm << " N m; force residual="
              << eq.force_residual << ", moment residual=" << eq.moment_residual
              << ", free residual=" << eq.free_residual
              << "; internal sum |F|=" << eq.internal_force_sum_norm
              << ", |M|=" << eq.internal_moment_sum_norm
              << " (element |M|=" << eq.element_moment_sum_norm
              << ", tie |M|=" << eq.tie_moment_sum_norm << ")" << std::endl;

    // Stress metrics.
    std::vector<double> nodal_sum(m.num_nodes(), 0.0);
    std::vector<int> nodal_cnt(m.num_nodes(), 0);
    for (int e = 0; e < m.num_tet10s(); ++e) {
        double vm = stresses[e].von_mises;
        const auto& el = m.tet10_elements[e];
        for (int k = 0; k < 10; ++k) {
            nodal_sum[el[k]] += vm;
            nodal_cnt[el[k]] += 1;
        }
    }
    std::vector<double> nodal_vm(m.num_nodes(), 0.0);
    double global_nodal_vm = 0.0;
    for (int i = 0; i < m.num_nodes(); ++i) {
        if (nodal_cnt[i] > 0) nodal_vm[i] = nodal_sum[i] / nodal_cnt[i];
        global_nodal_vm = std::max(global_nodal_vm, nodal_vm[i]);
    }
    write_static_bin(out_prefix + "_results.bin", m, u, nodal_vm);

    json::Value out = json::Value::object();
    out.set("case", json::Value::string(load_case));
    out.set("pose", json::Value::string(pose));
    out.set("mesh", json::Value::string(mesh_path));
    out.set("load_nominal_N", json::Value::number(load_n));
    out.set("nodes", json::Value::number(m.num_nodes()));
    out.set("tet10s", json::Value::number(m.num_tet10s()));
    out.set("dofs", json::Value::number(m.num_dofs()));
    out.set("structural_components", json::Value::number(n_comp));
    out.set("wrist_fixed_nodes", json::Value::number(fixed_nodes));
    out.set("wrist_fixed_dofs", json::Value::number(3 * fixed_nodes));
    out.set("tie_constraints_pin_bore", json::Value::number(total_pin_ties));
    out.set("tie_constraints_total", json::Value::number(static_cast<double>(m.tie_constraints.size() + dir_ties.size())));
    out.set("linear_solver", json::Value::string("CrucibleFEA Eigen SimplicialLDLT sparse direct"));
    out.set("solve_time_s", json::Value::number(solve_time_s));
    out.set("load_info", load_info);

    // equilibrium
    json::Value eqj = json::Value::object();
    put_vec(eqj, "applied_force_N", eq.f_applied);
    put_vec(eqj, "applied_moment_Nm", eq.m_applied);
    put_vec(eqj, "reaction_force_N", eq.f_react);
    put_vec(eqj, "reaction_moment_Nm", eq.m_react);
    eqj.set("force_residual", json::Value::number(eq.force_residual));
    eqj.set("moment_residual", json::Value::number(eq.moment_residual));
    eqj.set("free_dof_force_residual", json::Value::number(eq.free_residual));
    eqj.set("constrained_nodes", json::Value::number(eq.constrained_nodes));
    out.set("equilibrium", eqj);

    // Global displacement info
    double global_disp = 0.0;
    int global_disp_node = -1;
    for (int i = 0; i < m.num_nodes(); ++i) {
        double um = std::sqrt(std::pow(u[m.dof_index(i, 0)], 2) +
                              std::pow(u[m.dof_index(i, 1)], 2) +
                              std::pow(u[m.dof_index(i, 2)], 2));
        if (um > global_disp) { global_disp = um; global_disp_node = i; }
    }
    out.set("max_displacement_mm", json::Value::number(global_disp * 1000.0));
    if (global_disp_node >= 0) {
        Vec3 gp = node_pos(m, global_disp_node) * 1000.0;
        json::Value pv = json::Value::array();
        pv.push(json::Value::number(gp.x));
        pv.push(json::Value::number(gp.y));
        pv.push(json::Value::number(gp.z));
        out.set("max_displacement_node_mm", pv);
    }

    // Component peak stresses and nodal averaged peaks.
    json::Value comp_stress = json::Value::object();
    double min_fos_al = 1e30, min_fos_steel = 1e30;
    std::string min_fos_al_comp, min_fos_steel_comp;
    for (const auto& c : comps) {
        double peak = 0.0, peak_nodal = 0.0;
        int peak_elem = -1, peak_node = -1;
        for (int e : c.elems) {
            double vm = stresses[e].von_mises;
            if (vm > peak) { peak = vm; peak_elem = e; }
        }
        for (int nid : c.nodes) {
            if (nodal_vm[nid] > peak_nodal) { peak_nodal = nodal_vm[nid]; peak_node = nid; }
        }
        json::Value cj = json::Value::object();
        cj.set("material", json::Value::string(c.is_steel ? "17-4PH H900" : "Al 7075-T6"));
        cj.set("Sy_MPa", json::Value::number(c.Sy / 1e6));
        cj.set("peak_elem_vm_MPa", json::Value::number(peak / 1e6));
        cj.set("peak_nodal_vm_MPa", json::Value::number(peak_nodal / 1e6));
        cj.set("peak_elem_vm_Pa", json::Value::number(peak));
        cj.set("peak_nodal_vm_Pa", json::Value::number(peak_nodal));
        if (peak > 0.0) {
            cj.set("min_yield_fos", json::Value::number(c.Sy / peak));
            if (c.is_steel) {
                if (c.Sy / peak < min_fos_steel) { min_fos_steel = c.Sy / peak; min_fos_steel_comp = c.name; }
            } else {
                if (c.Sy / peak < min_fos_al) { min_fos_al = c.Sy / peak; min_fos_al_comp = c.name; }
            }
        }
        if (peak_elem >= 0) {
            const auto& el = m.tet10_elements[peak_elem];
            Vec3 ctr{0, 0, 0};
            for (int k = 0; k < 4; ++k) ctr += node_pos(m, el[k]);
            ctr = ctr / 4.0 * 1000.0;
            json::Value p = json::Value::array();
            p.push(json::Value::number(ctr.x)); p.push(json::Value::number(ctr.y)); p.push(json::Value::number(ctr.z));
            cj.set("peak_elem_center_mm", p);
        }
        cj.set("mesh_volume_mm3", json::Value::number(c.mesh_volume_m3 * 1e9));
        cj.set("cad_volume_mm3", json::Value::number(c.cad_volume_m3 * 1e9));
        comp_stress.set(c.name, cj);
    }
    out.set("component_stress", comp_stress);
    out.set("global_peak_elem_vm_MPa", json::Value::number([&]() {
        double pk = 0.0;
        for (const auto& s : stresses) pk = std::max(pk, s.von_mises);
        return pk / 1e6;
    }()));
    out.set("global_peak_nodal_vm_MPa", json::Value::number(global_nodal_vm / 1e6));
    out.set("min_yield_fos_aluminum", json::Value::number(min_fos_al));
    out.set("min_yield_fos_aluminum_component", json::Value::string(min_fos_al_comp));
    out.set("min_yield_fos_steel", json::Value::number(min_fos_steel));
    out.set("min_yield_fos_steel_component", json::Value::string(min_fos_steel_comp));

    // Palm region stresses and twist.
    double palm_wrist_z20 = 0.0, palm_wrist_10_25 = 0.0, palm_boss = 0.0, palm_rail = 0.0;
    Vec3 boss_center{-44.0e-3, 0.0, 27.0297e-3};
    std::vector<Vec3> act_pin_centers;
    for (const auto& c : comps) {
        if (c.name.rfind("actuator_pins", 0) == 0) act_pin_centers.push_back(c.center_m);
    }
    double palm_anchor = 0.0, palm_dorsal_bridge = 0.0, palm_mcp_pedestal = 0.0;
    double palm_bolt_lug = 0.0, palm_lower_rail = 0.0, palm_boss10 = 0.0;
    double palm_pinky_deck = 0.0, palm_ulnar_corner = 0.0;
    for (int e : comps[palm_id].elems) {
        const auto& el = m.tet10_elements[e];
        Vec3 ctr{0, 0, 0};
        for (int k = 0; k < 4; ++k) ctr += node_pos(m, el[k]);
        ctr = ctr / 4.0;
        double vm = stresses[e].von_mises;
        if (ctr.z <= 0.020) palm_wrist_z20 = std::max(palm_wrist_z20, vm);
        if (ctr.z >= 0.010 && ctr.z <= 0.025) palm_wrist_10_25 = std::max(palm_wrist_10_25, vm);
        double r_boss = std::hypot(ctr.x - boss_center.x, ctr.z - boss_center.z);
        if (r_boss <= 13e-3 && ctr.y <= 16e-3) palm_boss = std::max(palm_boss, vm);
        if (r_boss <= 10.5e-3 && ctr.y <= 16e-3) palm_boss10 = std::max(palm_boss10, vm);
        bool in_boss = (r_boss <= 15e-3 && ctr.y <= 16e-3);
        if (ctr.z > 0.020 && !in_boss && ctr.z > 0.025) palm_rail = std::max(palm_rail, vm);
        if (ctr.z >= 0.020 && ctr.z <= 0.075 && std::abs(ctr.x) >= 28e-3 && !in_boss)
            palm_lower_rail = std::max(palm_lower_rail, vm);
        if (ctr.z >= 0.055 && ctr.z <= 0.088 && ctr.y <= -0.002)
            palm_dorsal_bridge = std::max(palm_dorsal_bridge, vm);
        if (ctr.z >= 0.072 && ctr.z <= 0.095 && ctr.y > -0.002)
            palm_mcp_pedestal = std::max(palm_mcp_pedestal, vm);
        if (ctr.x >= 30e-3 && ctr.z >= 0.072 && ctr.z <= 0.082 && ctr.y <= 12e-3)
            palm_pinky_deck = std::max(palm_pinky_deck, vm);
        if (ctr.x >= 38e-3 && ctr.z >= 0.060 && ctr.z <= 0.095)
            palm_ulnar_corner = std::max(palm_ulnar_corner, vm);
        if (ctr.z <= 0.012) {
            for (const auto& hc : hole_c) {
                double r = std::hypot(ctr.x - hc[0], ctr.y - hc[1]);
                if (r <= 8e-3) palm_bolt_lug = std::max(palm_bolt_lug, vm);
            }
        }
        for (const auto& ac : act_pin_centers) {
            if ((ctr - ac).norm() <= 12e-3) palm_anchor = std::max(palm_anchor, vm);
        }
    }
    // palm elastic twist about Z at the upper palm band (z > 75 mm)
    double num = 0.0, den = 0.0;
    int twist_cnt = 0;
    for (int nid : comps[palm_id].nodes) {
        const auto& p = m.nodes[nid];
        if (p.z < 0.075) continue;
        double ux = u[m.dof_index(nid, 0)];
        double uy = u[m.dof_index(nid, 1)];
        num += p.x * uy - p.y * ux;
        den += p.x * p.x + p.y * p.y;
        twist_cnt++;
    }
    double palm_twist_rad = (den > 0.0) ? num / den : 0.0;
    json::Value pj = json::Value::object();
    pj.set("wrist_junction_z_le_20mm_peak_vm_MPa", json::Value::number(palm_wrist_z20 / 1e6));
    pj.set("wrist_junction_10_to_25mm_peak_vm_MPa", json::Value::number(palm_wrist_10_25 / 1e6));
    pj.set("cmc_boss_root_peak_vm_MPa", json::Value::number(palm_boss / 1e6));
    pj.set("cmc_boss_10mm_root_peak_vm_MPa", json::Value::number(palm_boss10 / 1e6));
    pj.set("perimeter_rail_peak_vm_MPa", json::Value::number(palm_rail / 1e6));
    pj.set("lower_palm_rail_peak_vm_MPa", json::Value::number(palm_lower_rail / 1e6));
    pj.set("wrist_bolt_lug_peak_vm_MPa", json::Value::number(palm_bolt_lug / 1e6));
    pj.set("pinky_ulnar_deck_peak_vm_MPa", json::Value::number(palm_pinky_deck / 1e6));
    pj.set("ulnar_corner_peak_vm_MPa", json::Value::number(palm_ulnar_corner / 1e6));
    pj.set("dorsal_bridge_peak_vm_MPa", json::Value::number(palm_dorsal_bridge / 1e6));
    pj.set("mcp_pedestal_peak_vm_MPa", json::Value::number(palm_mcp_pedestal / 1e6));
    pj.set("actuator_anchor_clevis_peak_vm_MPa", json::Value::number(palm_anchor / 1e6));
    pj.set("twist_about_z_rad", json::Value::number(palm_twist_rad));
    pj.set("twist_about_z_deg", json::Value::number(palm_twist_rad * 180.0 / M_PI));
    pj.set("twist_band_nodes", json::Value::number(twist_cnt));
    out.set("palm_regions", pj);

    // Palm upper-band deflection summary.
    {
        double pmax = 0.0, psum = 0.0;
        int pn = 0;
        for (int nid : comps[palm_id].nodes) {
            const auto& p = m.nodes[nid];
            if (p.z < 0.075) continue;
            double um = std::sqrt(std::pow(u[m.dof_index(nid, 0)], 2) +
                                  std::pow(u[m.dof_index(nid, 1)], 2) +
                                  std::pow(u[m.dof_index(nid, 2)], 2));
            pmax = std::max(pmax, um);
            psum += um;
            pn++;
        }
        out.set("palm_upper_band_max_disp_mm", json::Value::number(pmax * 1000.0));
        out.set("palm_upper_band_mean_disp_mm",
                json::Value::number(pn > 0 ? psum / pn * 1000.0 : 0.0));
    }

    // Component sub-region stresses (horn, PIP boss, thumb stack).
    {
        json::Value rj = json::Value::object();
        auto peak_in_radius = [&](const std::string& comp, const Vec3& ctr, double rad_m) {
            if (!comp_by_name.count(comp)) return 0.0;
            int cid = comp_by_name.at(comp);
            double pk = 0.0;
            for (int e : comps[cid].elems) {
                const auto& el = m.tet10_elements[e];
                Vec3 ec{0, 0, 0};
                for (int k = 0; k < 4; ++k) ec += node_pos(m, el[k]);
                ec = ec / 4.0;
                if ((ec - ctr).norm() <= rad_m) pk = std::max(pk, stresses[e].von_mises);
            }
            return pk / 1e6;
        };
        auto comp_peak = [&](const std::string& comp) {
            if (!comp_by_name.count(comp)) return 0.0;
            int cid = comp_by_name.at(comp);
            double pk = 0.0;
            for (int e : comps[cid].elems) pk = std::max(pk, stresses[e].von_mises);
            return pk / 1e6;
        };
        // Index horn pin: index_pins_* closest to actuator_1_clevis.
        if (comp_by_name.count("actuator_1_clevis")) {
            Vec3 clevis_c = comps[comp_by_name.at("actuator_1_clevis")].center_m;
            double best_d = 1e30;
            Vec3 horn_c{0, 0, 0};
            std::string horn_pin;
            for (const auto& c : comps) {
                if (c.name.rfind("index_pins_", 0) == 0) {
                    double d = (c.center_m - clevis_c).norm();
                    if (d < best_d) { best_d = d; horn_c = c.center_m; horn_pin = c.name; }
                }
            }
            rj.set("index_horn_pin", json::Value::string(horn_pin));
            put_vec(rj, "index_horn_pin_center_mm", horn_c, 1000.0);
            rj.set("index_proximal_horn_peak_vm_MPa",
                   json::Value::number(peak_in_radius("index_proximal", horn_c, 9e-3)));
        }
        // Pinky PIP pin: pinky_pins_* closest to midpoint of pinky proximal/middle.
        if (comp_by_name.count("pinky_proximal") && comp_by_name.count("pinky_middle")) {
            Vec3 pm = (comps[comp_by_name.at("pinky_proximal")].center_m +
                       comps[comp_by_name.at("pinky_middle")].center_m) * 0.5;
            double best_d = 1e30;
            Vec3 pip_c{0, 0, 0};
            for (const auto& c : comps) {
                if (c.name.rfind("pinky_pins_", 0) == 0) {
                    double d = (c.center_m - pm).norm();
                    if (d < best_d) { best_d = d; pip_c = c.center_m; }
                }
            }
            rj.set("pinky_pip_boss_peak_vm_MPa",
                   json::Value::number(peak_in_radius("pinky_middle", pip_c, 8e-3)));
            rj.set("pinky_proximal_clevis_peak_vm_MPa",
                   json::Value::number(peak_in_radius("pinky_proximal", pip_c, 9e-3)));
        }
        rj.set("thumb_pron_collar_peak_vm_MPa",
               json::Value::number(comp_peak("thumb_pron_collar")));
        rj.set("thumb_swivel_lug_peak_vm_MPa",
               json::Value::number(comp_peak("thumb_swivel_lug")));
        rj.set("thumb_cmc_housing_peak_vm_MPa",
               json::Value::number(comp_peak("thumb_cmc_housing")));
        rj.set("thumb_cmc_yoke_peak_vm_MPa",
               json::Value::number(comp_peak("thumb_cmc_yoke")));
        rj.set("thumb_link1_peak_vm_MPa", json::Value::number(comp_peak("thumb_link1")));
        rj.set("thumb_proximal_peak_vm_MPa",
               json::Value::number(comp_peak("thumb_proximal")));
        rj.set("index_link1_peak_vm_MPa", json::Value::number(comp_peak("index_link1")));
        rj.set("index_link2_peak_vm_MPa", json::Value::number(comp_peak("index_link2")));
        for (int k = 1; k <= 4; ++k) {
            rj.set("actuator_" + std::to_string(k) + "_slider_rod_peak_vm_MPa",
                   json::Value::number(comp_peak("actuator_" + std::to_string(k) + "_slider_rod")));
            rj.set("actuator_" + std::to_string(k) + "_housing_peak_vm_MPa",
                   json::Value::number(comp_peak("actuator_" + std::to_string(k) + "_housing")));
        }
        out.set("component_regions", rj);
    }

    // Displacement metrics for selected load regions.
    json::Value dispj = json::Value::object();
    for (size_t k = 0; k < disp_node_sets.size(); ++k) {
        Vec3 mu = mean_displacement(m, u, disp_node_sets[k]);
        json::Value dj = json::Value::object();
        put_vec(dj, "mean_displacement_mm", mu, 1000.0);
        dj.set("mean_total_mm", json::Value::number(mu.norm() * 1000.0));
        dj.set("mean_along_load_mm", json::Value::number(mu.dot(disp_load_dir[k]) * 1000.0));
        dj.set("mean_along_pad_normal_mm", json::Value::number(mu.dot(disp_normals[k]) * 1000.0));
        double umax = 0.0;
        for (int nid : disp_node_sets[k]) {
            double um = std::sqrt(std::pow(u[m.dof_index(nid, 0)], 2) +
                                  std::pow(u[m.dof_index(nid, 1)], 2) +
                                  std::pow(u[m.dof_index(nid, 2)], 2));
            umax = std::max(umax, um);
        }
        dj.set("max_node_disp_mm", json::Value::number(umax * 1000.0));
        dj.set("node_count", json::Value::number(static_cast<double>(disp_node_sets[k].size())));
        if (load_case == "pinch" || load_case == "pinch_normal") {
            double comp = std::abs(mu.dot(disp_load_dir[k])) * 1000.0 / load_n;
            dj.set("normal_deflection_mm", json::Value::number(mu.dot(disp_load_dir[k]) * 1000.0));
            dj.set("compliance_mm_per_N", json::Value::number(comp));
        } else if (load_case == "lateral" || load_case == "crate_push" ||
                   load_case == "pinky_catch") {
            double defl = std::abs(mu.dot(disp_load_dir[k])) * 1000.0;
            dj.set("lateral_deflection_mm", json::Value::number(defl));
            dj.set("lateral_compliance_mm_per_N", json::Value::number(defl / load_n));
        } else if (load_case == "back_snag" || load_case == "axial_poke" ||
                   load_case == "wall_brace" || load_case == "rack_bump" ||
                   load_case == "thumb_press" || load_case == "pipe_clamp" ||
                   load_case == "bar_hang") {
            double defl = std::abs(mu.dot(disp_load_dir[k])) * 1000.0;
            dj.set("deflection_along_load_mm", json::Value::number(defl));
            dj.set("compliance_mm_per_N", json::Value::number(defl / load_n));
            if (load_case == "bar_hang") {
                dj.set("vertical_deflection_mm", json::Value::number(defl));
            }
        }
        dispj.set(disp_set_names[k], dj);
    }
    out.set("deflections", dispj);
    if (load_case == "pinch_normal") {
        double di = std::abs(dispj.at("index_pad").at("normal_deflection_mm").as_double());
        double dt = std::abs(dispj.at("thumb_pad").at("normal_deflection_mm").as_double());
        out.set("pad_closure_deflection_mm", json::Value::number(di + dt));
        out.set("pad_closure_compliance_mm_per_N",
                json::Value::number((di + dt) / load_n));
    }
    if (load_case == "wrench_twist") {
        double num_z = 0.0, den_z = 0.0;
        for (size_t k = 0; k < disp_node_sets.size(); ++k) {
            for (int nid : disp_node_sets[k]) {
                double px = m.nodes[nid].x;
                double py = m.nodes[nid].y;
                double ux = u[m.dof_index(nid, 0)];
                double uy = u[m.dof_index(nid, 1)];
                num_z += px * uy - py * ux;
                den_z += px * px + py * py;
            }
        }
        double twist_rad = (den_z > 0.0) ? num_z / den_z : 0.0;
        double twist_deg = std::abs(twist_rad) * 180.0 / M_PI;
        out.set("wrench_twist_angle_deg", json::Value::number(twist_deg));
        out.set("wrench_torsional_stiffness_Nm_per_deg",
                json::Value::number(twist_deg > 1e-12 ? load_n / twist_deg : 0.0));
    }
    if (load_case == "jar_twist") {
        // Compute effective twist angle (deg) of the 5 contact zones about grasp_ctr X-axis.
        const auto* gc = load_info.find("grasp_centroid_mm");
        Vec3 gcm{0, 0, 0};
        if (gc && gc->is_array() && gc->items().size() == 3) {
            gcm = get_vec(*gc) * 1e-3;
        }
        double num_t = 0.0, den_t = 0.0;
        for (size_t k = 0; k < disp_node_sets.size(); ++k) {
            for (int nid : disp_node_sets[k]) {
                double ry = m.nodes[nid].y - gcm.y;
                double rz = m.nodes[nid].z - gcm.z;
                double uy = u[m.dof_index(nid, 1)];
                double uz = u[m.dof_index(nid, 2)];
                num_t += ry * uz - rz * uy;
                den_t += ry * ry + rz * rz;
            }
        }
        double twist_rad = (den_t > 0.0) ? num_t / den_t : 0.0;
        double twist_deg = std::abs(twist_rad) * 180.0 / M_PI;
        out.set("jar_twist_angle_deg", json::Value::number(twist_deg));
        out.set("jar_torsional_stiffness_Nm_per_deg",
                json::Value::number(twist_deg > 1e-12 ? load_n / twist_deg : 0.0));
    }

    // Joint reactions from pin-bore projected tie constraints.
    std::map<int, std::map<int, Vec3>> pin_master_force;
    std::map<int, std::map<int, int>> pin_master_count;
    for (size_t ti = 0; ti < tie_meta.size(); ++ti) {
        const auto& tm = tie_meta[ti];
        if (tm.kind != 0) continue;  // pin-bore only
        const auto& tc = m.tie_constraints[ti];
        int s = tc.slave_node;
        Vec3 rvec{0, 0, 0};
        for (int d = 0; d < 3; ++d) {
            double us = u[m.dof_index(s, d)];
            double um = 0.0;
            for (size_t k = 0; k < tc.master_nodes.size(); ++k)
                um += tc.weights[k] * u[m.dof_index(tc.master_nodes[k], d)];
            double fv = -tc.k * (us - um);  // resultant force on master body
            if (d == 0) rvec.x = fv;
            if (d == 1) rvec.y = fv;
            if (d == 2) rvec.z = fv;
        }
        pin_master_force[tm.slave_comp][tm.master_comp] += rvec;
        pin_master_count[tm.slave_comp][tm.master_comp] += 1;
    }
    for (const auto& dt : dir_ties) {
        if (!comps[dt.slave_comp].is_pin) continue;
        int s = dt.slave_node;
        double q = 0.0;
        for (int d = 0; d < 3; ++d) {
            double dc = (d == 0) ? dt.dir.x : (d == 1) ? dt.dir.y : dt.dir.z;
            q += dc * u[m.dof_index(s, d)];
        }
        for (int i = 0; i < 10; ++i) {
            int mn = dt.master_nodes[i];
            double w = dt.weights[i];
            if (w == 0.0 || mn < 0) continue;
            for (int d = 0; d < 3; ++d) {
                double dc = (d == 0) ? dt.dir.x : (d == 1) ? dt.dir.y : dt.dir.z;
                q -= w * dc * u[m.dof_index(mn, d)];
            }
        }
        Vec3 f_master = dt.dir * (-dt.k * q);
        pin_master_force[dt.slave_comp][dt.master_comp] += f_master;
        pin_master_count[dt.slave_comp][dt.master_comp] += 1;
    }
    // Effective axial contact span per pin/component pair for hand bearing checks.
    std::map<int, Vec3> pin_axes;
    for (const auto& c : comps) if (c.is_pin) pin_axes[c.id] = pin_axis_of(c);
    std::map<int, std::map<int, std::pair<double, double>>> pin_span;
    for (size_t ti = 0; ti < tie_meta.size(); ++ti) {
        const auto& tm = tie_meta[ti];
        if (tm.kind != 0) continue;
        Vec3 ax = pin_axes[tm.slave_comp];
        double prj = node_pos(m, m.tie_constraints[ti].slave_node).dot(ax);
        auto& sp = pin_span[tm.slave_comp][tm.master_comp];
        if (sp.first == 0.0 && sp.second == 0.0) { sp.first = prj; sp.second = prj; }
        else { sp.first = std::min(sp.first, prj); sp.second = std::max(sp.second, prj); }
    }
    json::Value joints = json::Value::array();
    std::vector<std::pair<double, std::string>> pin_peak_list;
    for (const auto& c : comps) {
        if (!c.is_pin) continue;
        auto it = pin_master_force.find(c.id);
        json::Value jj = json::Value::object();
        jj.set("pin", json::Value::string(c.name));
        Vec3 pc = c.center_m * 1000.0;
        json::Value pca = json::Value::array();
        pca.push(json::Value::number(pc.x)); pca.push(json::Value::number(pc.y)); pca.push(json::Value::number(pc.z));
        jj.set("center_mm", pca);
        json::Value contacts = json::Value::array();
        double peak_react = 0.0;
        std::string peak_contact;
        if (it != pin_master_force.end()) {
            for (const auto& kv : it->second) {
                int mid = kv.first;
                Vec3 f = kv.second;
                double fm = f.norm();
                if (fm > peak_react) { peak_react = fm; peak_contact = comps[mid].name; }
                json::Value cj = json::Value::object();
                cj.set("component", json::Value::string(comps[mid].name));
                put_vec(cj, "force_N", f);
                cj.set("magnitude_N", json::Value::number(fm));
                cj.set("tie_count", json::Value::number(pin_master_count[c.id][mid]));
                auto sp_it = pin_span[c.id].find(mid);
                double span_mm = 0.0;
                if (sp_it != pin_span[c.id].end())
                    span_mm = std::abs(sp_it->second.second - sp_it->second.first) * 1e3;
                cj.set("contact_axial_span_mm", json::Value::number(span_mm));
                contacts.push(cj);
            }
        }
        jj.set("contacts", contacts);
        jj.set("peak_reaction_N", json::Value::number(peak_react));
        jj.set("peak_contact_component", json::Value::string(peak_contact));
        joints.push(jj);
        pin_peak_list.push_back({peak_react, c.name});
    }
    out.set("pin_joint_reactions", joints);

    // Resultant loads through locked structural couplings (actuators, CMC drive, mount).
    std::map<std::pair<int, int>, Vec3> lock_force;
    std::map<std::pair<int, int>, int> lock_count;
    for (size_t ti = 0; ti < tie_meta.size(); ++ti) {
        const auto& tm = tie_meta[ti];
        if (tm.kind != 1) continue;
        const auto& tc = m.tie_constraints[ti];
        int s = tc.slave_node;
        for (int d = 0; d < 3; ++d) {
            double us = u[m.dof_index(s, d)];
            double um = 0.0;
            for (size_t k = 0; k < tc.master_nodes.size(); ++k)
                um += tc.weights[k] * u[m.dof_index(tc.master_nodes[k], d)];
            double fv = -tc.k * (us - um);
            if (d == 0) lock_force[{tm.slave_comp, tm.master_comp}].x += fv;
            if (d == 1) lock_force[{tm.slave_comp, tm.master_comp}].y += fv;
            if (d == 2) lock_force[{tm.slave_comp, tm.master_comp}].z += fv;
        }
        lock_count[{tm.slave_comp, tm.master_comp}]++;
    }
    json::Value locks = json::Value::array();
    for (const auto& kv : lock_force) {
        json::Value lj = json::Value::object();
        lj.set("slave_component", json::Value::string(comps[kv.first.first].name));
        lj.set("master_component", json::Value::string(comps[kv.first.second].name));
        put_vec(lj, "force_N", kv.second);
        lj.set("magnitude_N", json::Value::number(kv.second.norm()));
        lj.set("constraint_count", json::Value::number(lock_count[kv.first]));
        locks.push(lj);
    }
    out.set("locked_coupling_reactions", locks);
    out.set("results_bin", json::Value::string(out_prefix + "_results.bin"));

    // Summary output JSON file.
    std::ofstream js(out_prefix + ".json");
    js << out.dump(true) << std::endl;

    // Console highlights
    std::cout << "Max displacement: " << global_disp * 1000.0 << " mm" << std::endl;
    std::cout << "Global peak element VM: " << out.at("global_peak_elem_vm_MPa").as_double()
              << " MPa; nodal averaged peak VM: " << out.at("global_peak_nodal_vm_MPa").as_double()
              << " MPa" << std::endl;
    std::cout << "Wrote " << out_prefix << ".json and _results.bin" << std::endl;
    return 0;
}
