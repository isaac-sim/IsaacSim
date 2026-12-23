// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// TypeScript checks production names; ESLint also checks the JavaScript test harnesses.
// Applications reuse this configuration.
import tseslint from 'typescript-eslint';

// Only .mjs test harnesses need ESLint globals; tsc checks names in TypeScript.
const TEST_GLOBALS = {
  AbortController: 'readonly', AbortSignal: 'readonly', Buffer: 'readonly',
  Response: 'readonly', TextEncoder: 'readonly', URL: 'readonly',
  clearTimeout: 'readonly', console: 'readonly', global: 'readonly',
  performance: 'readonly', process: 'readonly', queueMicrotask: 'readonly',
  setImmediate: 'readonly', setTimeout: 'readonly', window: 'readonly',
};

const CORRECTNESS = {
  // The whole point.
  'no-undef': 'error',
  // A name bound and never used is usually half of an edit that did not finish -- the
  // same shape as the bug above, seen from the other side.
  'no-unused-vars': ['error', { args: 'none', varsIgnorePattern: '^_' }],
  // Each of these is a bug, not a preference.
  'no-dupe-keys': 'error',
  'no-dupe-args': 'error',
  'no-duplicate-case': 'error',
  'no-unreachable': 'error',
  'no-self-assign': 'error',
  'no-self-compare': 'error',
  'no-constant-condition': ['error', { checkLoops: false }],
  'no-unsafe-negation': 'error',
  'no-cond-assign': 'error',
  'valid-typeof': 'error',
  'use-isnan': 'error',
  // `await` inside a loop is often deliberate here -- the poll loop is exactly that --
  // so it is not an error, but a promise nobody handles is.
  'no-async-promise-executor': 'error',
};

export default [
  {
    ignores: ['node_modules/**', 'dist/**', '.client-build/**'],
  },
  {
    files: ['**/*.ts', '**/*.cts'],
    languageOptions: { parser: tseslint.parser },
    plugins: { '@typescript-eslint': tseslint.plugin },
    rules: {
      ...CORRECTNESS,
      // tsc resolves TypeScript names and catches undeclared globals.
      'no-undef': 'off',
      'no-unused-vars': 'off',
      '@typescript-eslint/no-unused-vars': ['error', { args: 'none', varsIgnorePattern: '^_' }],
      '@typescript-eslint/no-explicit-any': 'error',
      '@typescript-eslint/ban-ts-comment': ['error', { 'ts-expect-error': 'allow-with-description' }],
    },
  },
  {
    files: ['tests/**/*.mjs'],
    languageOptions: {
      ecmaVersion: 'latest',
      sourceType: 'module',
      globals: TEST_GLOBALS,
    },
    rules: CORRECTNESS,
  },
];
