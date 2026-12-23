// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Load the app's renderer entry, which calls startApp(manifest).
//
// index.html is the framework's and knows no app. The main process names the entry in
// the page URL (`?entry=`) from the app manifest, and serves the app's renderer modules
// under `app/`, beside this shell.

//: A relative module path, and nothing that could leave the app's directory.
const ENTRY = /^[\w.-]+(\/[\w.-]+)*\.js$/;

const entry = new URLSearchParams(location.search).get('entry') || 'index.js';
if (!ENTRY.test(entry) || entry.includes('..')) {
  throw new Error(`refusing app entry '${entry}'`);
}
import(`./app/${entry}`).catch((error) => {
  console.error(`could not load app entry '${entry}':`, error);
});
