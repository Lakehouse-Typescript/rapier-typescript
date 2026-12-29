import assert from "node:assert/strict"
import { execFileSync } from "node:child_process"
import { mkdtempSync, rmSync, writeFileSync } from "node:fs"
import { tmpdir } from "node:os"
import { resolve, join } from "node:path"
import { runInNewContext } from "node:vm"
import { buildSync } from "esbuild"

const cwd = mkdtempSync(join(tmpdir(), "rapier consumer-"))
const run = (cmd, args) =>
  execFileSync(cmd, args, { cwd, encoding: "utf8", stdio: ["ignore", "pipe", "inherit"] })
try {
  const [archive] = JSON.parse(
    execFileSync("npm", ["pack", "--ignore-scripts", "--json", "--pack-destination", cwd], {
      encoding: "utf8",
    }),
  )
  const files = archive.files.map((f) => f.path)
  for (const name of [
    "dist/index.js",
    "dist/index.d.ts",
    "dist/collision.js",
    "dist/body.js",
    "dist/body.d.ts",
    "examples/crates.mjs",
    "LICENSE",
    "README.md",
    "reference/README.md",
  ]) {
    assert.ok(files.includes(name), "Missing " + name)
  }
  assert.ok(
    !files.some(
      (name) => name.endsWith(".wasm") || name.includes("node_modules/") || name.startsWith("test/"),
    ),
  )
  writeFileSync(join(cwd, "package.json"), JSON.stringify({ type: "module", private: true }))
  run("npm", [
    "install",
    "--offline",
    "--ignore-scripts",
    "--no-audit",
    "--no-fund",
    join(cwd, archive.filename),
  ])
  const program = `
    import {PhysicsWorld} from "rapier-typescript"
    const w=new PhysicsWorld({gravity:[0,0,-10]})
    const b=w.createBody({shape:{type:"sphere",radius:.25},position:[0,0,7],mass:2})
    b.applyImpulse([4,0,0])
    w.step(60)
    if(Math.abs(b.position[0]-2)>1e-8 || Math.abs(b.position[2]-2)>1e-8)throw new Error("Trajectory mismatch")
    console.log("ok")
  `
  writeFileSync(join(cwd, "trial.ts"), program)
  run(resolve("node_modules/.bin/tsc"), [
    "--noEmit",
    "--strict",
    "--module",
    "nodenext",
    "--target",
    "es2022",
    "trial.ts",
  ])
  assert.equal(run(process.execPath, ["--input-type=module", "-e", program]).trim(), "ok")
  const bundle = buildSync({
    absWorkingDir: cwd,
    entryPoints: ["trial.ts"],
    platform: "browser",
    format: "iife",
    bundle: true,
    write: false,
    metafile: true,
  })
  assert.ok(
    Object.keys(bundle.metafile.inputs).every(
      (file) => file === "trial.ts" || file.startsWith("node_modules/rapier-typescript/dist/"),
    ),
  )
  let output = ""
  runInNewContext(bundle.outputFiles[0].text, { console: { log: (s) => (output = s) } })
  assert.equal(output, "ok")
  assert.match(run(process.execPath, ["node_modules/rapier-typescript/examples/crates.mjs"]), /2\.00/)
  console.log(
    `Installed ${archive.filename} (${archive.size} bytes). Verified declarations, the example and independent Node and browser bundles.`,
  )
} finally {
  rmSync(cwd, { recursive: true, force: true })
}
