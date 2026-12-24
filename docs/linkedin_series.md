# LinkedIn Series: Building a Humanoid Robotic Hand

This file contains a 10-post LinkedIn series about the Rev D humanoid dexterous hand.

- Voice: first person, solo builder. No invented job title or bio.
- Audience: non-technical readers who want to understand what it takes to build humanoid hardware.
- Length: 120 to 180 words per post.
- Style: no hashtags, no emojis, no em dashes, no double hyphens.
- Visuals: general suggestions only.
- Source material: real decisions and tradeoffs from the project. Numbers are kept sparse.
- Validation note: the design is CAD and FEA verified, not physically tested. This is stated in Part 1 and in the FEA posts.

## Series Map

<table>
  <thead>
    <tr><th>Part</th><th>Topic</th><th>Core idea</th><th>Visual idea</th></tr>
  </thead>
  <tbody>
    <tr><td>1</td><td>Full assembly</td><td>What the hand is, what it is made of, and why the actuators are exposed</td><td>Hero render of the open hand, or the short pose reel</td></tr>
    <tr><td>2</td><td>Design process</td><td>How the hand changed from a 45-part first version to the 67-part Rev D</td><td>Three side-by-side iteration renders</td></tr>
    <tr><td>3</td><td>Real-world implications</td><td>Why humanoid hands matter and when a simple gripper is the better choice</td><td>Hand holding a tool or object, or a humanoid robot context shot</td></tr>
    <tr><td>4</td><td>Thumb</td><td>Four thumb controls, the compact swivel, and why the thumb is the hardest part</td><td>Close-up of the thumb stack and the red pronation collar</td></tr>
    <tr><td>5</td><td>Finger and phalanx</td><td>Four-bar linkage, light fingers, rounded tips, and sideways snag weakness</td><td>Exploded or cutaway view of one finger</td></tr>
    <tr><td>6</td><td>Palm chassis</td><td>Rigid dorsal bridge, wrist flange, and why overbuilding the palm is useful</td><td>Dorsal view of the palm frame with the wrist flange</td></tr>
    <tr><td>7</td><td>Actuators</td><td>Lead screw, anti-rotation key, exposed slot, and the speed versus force tradeoff</td><td>Macro shot of the slotted actuator or a cutaway</td></tr>
    <tr><td>8</td><td>Knuckle joints</td><td>Pins, forks, rounded bosses, and where joint load concentrates</td><td>Close-up of a knuckle joint or a section view</td></tr>
    <tr><td>9</td><td>FEA explained</td><td>What finite element analysis is, in plain language</td><td>Colorful stress map with a simple caption</td></tr>
    <tr><td>10</td><td>FEA results</td><td>What the simulation says about everyday loads and what it does not prove</td><td>Safety factor chart or deflected shape image</td></tr>
  </tbody>
</table>

## Suggested Cadence

Post two times per week, on Tuesday and Thursday, for five weeks. If you want faster momentum, post three times per week over about three and a half weeks. Keep the order, because each post opens with a callback to the previous one.

## Part 1 of 10: The Hand

**Visual idea:** Hero render of the open hand, or the short pose reel showing open, pinch, fist, and thumbs-up.

**Post copy:**

I built a robotic hand. Not a kit or a movie prop. It is a full CAD assembly with 67 parts that can open, pinch, close into a fist, and give a thumbs-up.

The hand is right-handed and weighs about 487 grams, roughly a small water bottle. The frame and fingers are aluminum, the pins and screws are steel, and the fingertips have silicone pads for grip. Four small lead-screw actuators sit in the palm and drive the four fingers through a four-bar linkage. The thumb has its own multi-axis chain so it can rotate and oppose the fingers.

I kept the actuators exposed on purpose. It looks more mechanical, but I can see how it moves and service a part without opening a sealed shell. The tradeoff is a slightly bulkier palm and more places for dust to get in.

This is a CAD and simulation-verified design, not a physically tested prototype yet.

What would you want a robot hand to do first?

Next: how the hand changed across three revisions.

## Part 2 of 10: The Design Process

**Visual idea:** Three iteration renders side by side, labeled Master and V2, Rev C, and Rev D.

**Post copy:**

The first version had 45 parts and a square window-frame palm. It looked like a robot hand but did not move like a human one.

Rev C was a bigger jump. I moved to exposed slotted actuators, revised the palm and thumb chain, and added a thumbs-up pose. It got my first drawing package. Rev D tightened the idea. I shortened the actuators, rounded the joints and fingertips, added a thumb swivel, and tuned the pinch to a 4.0 mm gap. The final assembly has 67 parts and five drawing sheets.

Every revision added parts, but the goal was not complexity. It was more human motion and load paths easier to check. The hardest part was not drawing a finger. It was deciding what to keep rigid, what to let move, and where to put the actuators so the hand still looked like a hand.

Which part of a design process do you like most: the first sketch, the failed version, or the final polish?

Next: what a hand like this could do in the real world.

## Part 3 of 10: Real-World Implications

**Visual idea:** The hand holding a tool or object, or a wider shot that suggests a humanoid robot in a workplace.

**Post copy:**

A robotic hand is not another robot part. It is where a machine meets the physical world.

Humanoid robots are interesting because factories, warehouses, hospitals, and homes are built around human hands. A hand with a thumb that can oppose the fingers can pinch a screw, hold a tool, carry a box, or open a door. That is the bet behind them: if the hand can use our tools and fit our spaces, the rest of the robot becomes more useful.

But a human-like hand is not automatically the right answer. A simple two-finger gripper is cheaper, stronger, and easier to control. A five-finger hand adds parts, sensors, and failure points. The tradeoff is worth it when the job changes often and the environment is messy. That is where a dexterous hand earns its complexity.

The same questions show up in prosthetics and warehouse robots.

Would you trust a humanoid robot to pack your groceries or assemble your phone? What would it need to prove first?

Next: the thumb, the part that makes most of this possible.

## Part 4 of 10: The Thumb

**Visual idea:** Close-up of the thumb stack, showing the base joints and the red pronation collar.

**Post copy:**

If the palm is the foundation, the thumb is the reason the hand can do more than wave.

The thumb has four controls: opposition, swing, pronation, and IP flexion. It can move across the palm, tilt, rotate to face the fingers, and curl at the tip. I built it as a compact stack at the base of the palm with a coaxial swivel, so the thumb can turn without a bulky joint sticking out the side.

The challenge is that every extra degree of freedom adds a joint, a pin, and a load path. I put the swivel close to the palm to keep the hand narrow, but that concentrates force into a small journal. In simulation, the thumb swivel lug is the part that works hardest under a strong pipe clamp and a thumb press. That is useful. It tells me where to add material or rethink the joint before I cut metal.

What do you think is harder to design: a finger that curls, or a thumb that rotates and opposes?

Next: the fingers and phalanges.

## Part 5 of 10: Fingers and Phalanges

**Visual idea:** Exploded or cutaway view of one finger, showing the links, pins, and phalanges.

**Post copy:**

The fingers look simple from the outside. Inside, each one is a small linkage.

Each finger uses a four-bar linkage. A lead-screw actuator in the palm pushes two links, and those links curl the proximal, middle, and distal phalanges. Keeping the actuator in the palm makes the finger light and the hand look more human. The cost is more pins, links, and load paths.

I rounded the joints and added fingertip domes so the hand can roll over surfaces and pinch small parts without sharp corners. Silicone pads sit in pockets on the palmar side for grip without making the finger soft.

The finger is stronger when it curls than when something snags it sideways. In simulation, the middle finger's proximal phalanx governs in a heavy bar catch, and the index finger is the weak point in a backward snag. That matches the intuition: fingers are built for curling, not for being pulled sideways.

Would you rather have a stronger grip or a more human-looking finger?

Next: the palm chassis that holds it all together.

## Part 6 of 10: The Palm Chassis

**Visual idea:** Dorsal view of the palm frame with the wrist flange, or a render that shows the open palmar side and actuator mounts.

**Post copy:**

A hand needs a frame. The palm is where the fingers, thumb, actuators, and wrist meet.

I built the palm as a static dorsal bridge: a stiff frame on the back of the hand with an ISO wrist flange and four bolt holes. The four finger actuators mount inside, and the palmar side stays open for pads and access. That gives a clean load path from the fingertips to the wrist and keeps the fingers light.

The tradeoff is mass and shape. A real palm is soft. Mine is a rigid machined frame, so it is heavier and less organic. I accepted that because the palm protects the actuators and pins, and a stiff frame makes the fingers feel more precise.

In simulation, the palm is overbuilt for most daily loads. It barely moves in a wall brace or crate push and keeps a large safety margin. That is the overbuild I want in the part that holds everything together.

Should a robot hand look human, or just do the job well?

Next: the actuators that make it move.

## Part 7 of 10: The Actuators

**Visual idea:** Macro shot of the slotted actuator, or a cutaway that shows the screw, nut, key, and pushrod.

**Post copy:**

The palm holds the frame. The actuators turn a static shape into a hand.

Each finger has an exposed lead-screw actuator in the palm. A screw turns, a nut travels along it, and a hollow pushrod pushes the finger linkage. A key in a barrel slot stops the nut spinning, so rotation becomes straight-line motion. The screw and pushrod are steel, and the housing and clevis are aluminum.

I kept the actuators exposed so I can see how the hand moves and service a part without a sealed shell. The downside is that the screw is open to dust and damage, and a fine lead screw trades speed for force. The finger moves slower but can push harder for the same torque.

In simulation, the actuator clevis and pushrod hold up in a heavy bar catch, and the pushrod has a large buckling margin. The slot and key are the parts I watch most, so I modeled that subassembly separately.

Would you rather have a fast hand or a strong hand?

Next: the knuckle joints that connect everything.

## Part 8 of 10: Knuckle Joints

**Visual idea:** Close-up of a knuckle joint, or a section view that shows the pin, fork, and tongue.

**Post copy:**

Fingers and actuators get attention. Knuckles are where the hand bends.

Each finger has three joints: the knuckle at the palm, the middle joint, and the fingertip joint. A steel pin passes through a fork and a tongue, carrying the load while the parts rotate around it. Every joint must carry load, allow rotation, and stay compact.

A pin through a fork is simple, but the fork cheeks and pin bore take the load, and the joint gets wider with more material. I used rounded and closed pin bosses to avoid sharp corners and spread the load. That makes the joint bigger and adds machining steps, but it cuts stress concentrations.

In simulation, the middle finger's knuckle pin and proximal clevis are hot spots in a heavy bar catch, and the pinky middle joint shows up in a sideways bin catch. The joints are not failing, but they are the first place I would add material.

What is more important in a joint: range of motion, strength, or simplicity?

Next: how I checked all of this without building it first.

## Part 9 of 10: What Is FEA?

**Visual idea:** A colorful stress map with a simple caption that points out where the part is working hardest.

**Post copy:**

I have been talking about simulation. If FEA is new, this is for you.

FEA stands for finite element analysis. You take a 3D model, break it into tiny pieces, and ask a computer how each piece moves and stretches under load. Then you add the results to see where the part works hardest. Think of a fishing net: pull one corner and the net changes shape. FEA does that math for a solid part with millions of pieces.

The output is a stress map and a safety factor. Stress is how hard the material works, deflection is how much it bends, and safety factor is how many times stronger the part is than the load.

FEA is not a physical test. It is only as good as the loads, materials, and assumptions you give it. My study is solution-verified, not test-validated. The math checks out, but I have not pulled on a real hand.

Did that make FEA less mysterious? What would you test first on a real hand?

Next: what the results mean for everyday use.

## Part 10 of 10: What the FEA Results Mean

**Visual idea:** Safety factor chart or a deflected shape image, with a simple callout on the thumb swivel and finger knuckles.

**Post copy:**

Last post I explained FEA. Does the hand hold up in normal use?

I tested it in simulation against real loads: hanging from a bar, catching a falling load, twisting a wrench, clamping a pipe, pinching a bracket, a thumb press, and snagging a finger.

The short version: the hand has a large margin in most daily loads. The palm and wrist are stiff, and the fingers strong when curled. The thumb swivel and knuckles work hardest under extreme loads.

In the heaviest case, a 600 N dynamic catch, the lowest safety factor is 3.54 on an aluminum finger part. That means it is 3.5 times stronger. The thumb swivel is the first place I would reinforce for clamp loads.

A safety factor above 1 is not indestructible. Real parts have scratches, tolerances, and fatigue. These are simulation results, not test data. Next comes a prototype.

If you were designing a robot hand, which everyday task would you test first?

That wraps the series. Next I move from CAD to a prototype and share what breaks first.
