const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const validator = require('gltf-validator');

async function main() {
  const [file, reportPath] = process.argv.slice(2);
  assert(file, 'usage: node validate_helio_glb.cjs hybrid_hero.glb [report.json]');
  const bytes = fs.readFileSync(file);
  const result = await validator.validateBytes(bytes, { uri: path.basename(file), maxIssues: 0 });
  if (reportPath) fs.writeFileSync(reportPath, JSON.stringify(result, null, 2));
  const { numErrors, numWarnings, numInfos, numHints } = result.issues;
  assert.equal(numErrors, 0, JSON.stringify(result.issues.messages));
  assert.equal(numWarnings, 0, JSON.stringify(result.issues.messages));

  assert.equal(bytes.toString('ascii', 0, 4), 'glTF');
  const jsonEnd = 20 + bytes.readUInt32LE(12);
  const doc = JSON.parse(bytes.toString('utf8', 20, jsonEnd));
  const bin = jsonEnd + 8;
  assert.equal(doc.skins.length, 1, 'one coherent HELIO skin expected');
  const [skin] = doc.skins;
  const jointSet = new Set(skin.joints);
  assert(jointSet.has(skin.skeleton));
  assert.equal(doc.accessors[skin.inverseBindMatrices].type, 'MAT4');
  assert.equal(doc.accessors[skin.inverseBindMatrices].count, jointSet.size);
  let skinnedVertices = 0;
  let skinnedMeshes = 0;
  for (const node of doc.nodes.filter(n => n.skin !== undefined)) {
    assert.equal(node.skin, 0);
    assert(node.mesh !== undefined);
    skinnedMeshes++;
    for (const p of doc.meshes[node.mesh].primitives) {
      const { POSITION, JOINTS_0, WEIGHTS_0 } = p.attributes;
      assert.notEqual(JOINTS_0, undefined);
      assert.notEqual(WEIGHTS_0, undefined);
      const count = doc.accessors[POSITION].count;
      assert.equal(doc.accessors[JOINTS_0].count, count);
      assert.equal(doc.accessors[WEIGHTS_0].count, count);
      skinnedVertices += count;
    }
  }
  assert(skinnedVertices > 0, 'no skinned vertices');

  const clip = doc.animations.find(a => a.name === 'idle_and_scan');
  assert(clip, 'idle_and_scan missing');
  const maxAngles = {};
  for (const { sampler, target } of clip.channels) {
    assert.equal(target.path, 'rotation');
    assert(jointSet.has(target.node));
    const rest = doc.nodes[target.node].rotation ?? [0, 0, 0, 1];
    const access = doc.accessors[clip.samplers[sampler].output];
    assert.equal(access.type, 'VEC4');
    assert.equal(access.componentType, 5126);
    const view = doc.bufferViews[access.bufferView];
    const offset = bin + (view.byteOffset ?? 0) + (access.byteOffset ?? 0);
    let max = 0;
    for (let key = 0; key < access.count; key++) {
      const start = offset + key * (view.byteStride ?? 16);
      const dot = rest.reduce((d, v, component) => d + v * bytes.readFloatLE(start + 4 * component), 0);
      max = Math.max(max, 2 * Math.acos(Math.min(1, Math.abs(dot))) * 180 / Math.PI);
    }
    maxAngles[doc.nodes[target.node].name] = max;
  }
  for (const [name, degrees] of Object.entries({ head: 25, jaw: 24, wing_L_upper: 35, wing_R_upper: 35 })) {
    assert(Math.abs(maxAngles[name] - degrees) < 0.05, `${name}: expected ${degrees}°, got ${maxAngles[name]}°`);
  }
  console.log(JSON.stringify({ version: validator.version(), numErrors, numWarnings, numInfos, numHints,
    skinnedMeshes, skinnedVertices, joints: jointSet.size, maxAngles }, null, 2));
}

main().catch(e => {
  console.error(e);
  process.exitCode = 1;
});
