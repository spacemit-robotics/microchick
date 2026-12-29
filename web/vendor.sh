#!/bin/sh
# Copy the runtime files of the npm packages into vendor/ (so the page needs no npm / bundler). Run after npm install.
set -e
cd "$(dirname "$0")"
rm -rf vendor && mkdir -p vendor/three vendor/mujoco
cp node_modules/three/build/three.module.js node_modules/three/build/three.core.js node_modules/three/LICENSE vendor/three/
cp node_modules/@mujoco/mujoco/mujoco.js node_modules/@mujoco/mujoco/mujoco.wasm vendor/mujoco/
cp node_modules/@mujoco/mujoco/package.json vendor/mujoco/
node -e 'for (const p of ["three/package.json","@mujoco/mujoco/package.json"]) { const j=require("./node_modules/"+p); console.log(j.name, j.version); }' > vendor/VERSIONS
cat vendor/VERSIONS
