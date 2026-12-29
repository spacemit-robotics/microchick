// Node loader for the sim core (tests): assets from web/assets, MuJoCo from node_modules.
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import loadMujoco from "@mujoco/mujoco";
import { Chick } from "../src/chick.js";

const WEB = path.dirname(path.dirname(fileURLToPath(import.meta.url)));

export async function makeChick(opts = {}) {
  const mujoco = await loadMujoco();
  const A = path.join(WEB, "assets");
  const scene = JSON.parse(fs.readFileSync(path.join(A, "scene.json"), "utf8"));
  const xml = fs.readFileSync(path.join(A, "chick.xml"), "utf8");
  const meshes = new Map(scene.meshes.map((f) => [f, new Uint8Array(fs.readFileSync(path.join(A, "meshes", f)))]));
  return { mujoco, scene, chick: new Chick(mujoco, scene, xml, meshes, opts) };
}
