#!/usr/bin/env python3
"""Compatibility wrapper for the Rev D v2 verifier; run revD_verify.py."""

import sys

import revD_verify

if __name__ == "__main__":
    sys.exit(revD_verify.main())
