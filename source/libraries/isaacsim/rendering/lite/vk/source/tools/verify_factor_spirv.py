# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

# SPDX-License-Identifier: Apache-2.0
"""Reject compiler output that breaks strict factor arithmetic assumptions."""
import argparse
import pathlib
import struct
from embed_spirv import shader_words


def verify(data):
    words = shader_words(data)
    instructions = []
    offset = 5
    while offset < len(words):
        size, opcode = words[offset] >> 16, words[offset] & 0xffff
        instructions.append((opcode, words[offset + 1:offset + size]))
        offset += size
    capabilities = {args[0] for op, args in instructions if op == 17}
    entries = {args[1] for op, args in instructions if op == 15 and args[0] == 5}
    modes = {tuple(args) for op, args in instructions if op == 16}
    decorations = {(args[0], args[1]) for op, args in instructions if op == 71}
    arithmetic = {args[1] for op, args in instructions if op in (129, 131, 133)}
    if not {4466, 4467} <= capabilities or {10, 11} & capabilities:
        raise ValueError('Strict factors require FP32 RTE and signed exceptional-value controls, without Float64/Int64')
    if not entries or any((entry, mode, 32) not in modes for entry in entries for mode in (4461, 4462)):
        raise ValueError('Missing FP32 execution modes on a compute entry point')
    if not arithmetic or any((result, 42) not in decorations for result in arithmetic):
        raise ValueError('Every floating add, subtract and multiply must have NoContraction')
    if any(kind == 0 for _, kind in decorations):
        raise ValueError('RelaxedPrecision is incompatible with the strict arithmetic proof')
    if any(op == 12 or op in (136, 140, 141) for op, _ in instructions):
        raise ValueError('Unexpected extended arithmetic or floating divide/remainder')
    if any(op == 22 and args[1] != 32 for op, args in instructions):
        raise ValueError('Strict factor arithmetic must use FP32 types')
    return len(arithmetic)


def self_test():
    def instruction(opcode, *args):
        return [(len(args) + 1) << 16 | opcode, *args]
    rows = [instruction(17, 1), instruction(17, 4466), instruction(17, 4467),
            instruction(15, 5, 4, 0), instruction(16, 4, 4461, 32),
            instruction(16, 4, 4462, 32), instruction(22, 1, 32),
            instruction(71, 5, 42), instruction(129, 1, 5, 2, 3)]
    def binary(body):
        words = [0x07230203, 0x10600, 0, 10, 0] + sum(body, [])
        return struct.pack(f'<{len(words)}I', *words)
    assert verify(binary(rows)) == 1
    rejected = [rows[:index] + rows[index + 1:] for index in (1, 2, 3, 4, 5, 7)]
    rejected += [rows + [instruction(op, *args)] for op, args in
                 [(17, (10,)), (17, (11,)), (71, (5, 0)), (12, (1, 6, 7, 50)),
                  (22, (6, 64)), (136, (1, 6, 2, 3))]]
    for body in rejected:
        try:
            verify(binary(body))
        except ValueError:
            continue
        raise AssertionError('Unsafe strict arithmetic module was accepted')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', nargs='?', type=pathlib.Path)
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args()
    if args.self_test:
        self_test()
    elif args.source:
        print(f'Strict factor SPIR-V: {verify(args.source.read_bytes())} protected arithmetic operations')
    else:
        parser.error('provide a SPIR-V module or --self-test')
