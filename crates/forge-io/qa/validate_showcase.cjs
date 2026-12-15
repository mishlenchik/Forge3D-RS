// Optional QA only; Forge3D, the recipe and the exporter do not depend on Node.
const assert = require('node:assert/strict');
const crypto = require('node:crypto');
const fs = require('node:fs');
const path = require('node:path');
const validator = require('gltf-validator');

async function main() {
  const [file, reportPath] = process.argv.slice(2);
  assert(file, 'usage: node validate_showcase.cjs winter_city_showcase.glb [report.json]');
  const bytes = fs.readFileSync(file);
  const result = await validator.validateBytes(bytes, { uri: path.basename(file), maxIssues: 0 });
  const artifact_sha256 = crypto.createHash('sha256').update(bytes).digest('hex');
  if (reportPath) {
    assert.notEqual(path.resolve(reportPath), path.resolve(file));
    fs.writeFileSync(reportPath, JSON.stringify({ ...result, artifact_sha256 }, null, 2) + '\n');
  }
  const { numErrors, numWarnings, numInfos, numHints } = result.issues;
  const summary = { artifact_sha256, numErrors, numWarnings, numInfos, numHints };
  console.log(JSON.stringify(summary));
  // A successful JS call by itself does not imply the asset is valid.
  assert.equal(numErrors, 0, JSON.stringify(result.issues.messages.slice(0, 10)));
  assert.equal(numWarnings, 0, JSON.stringify(result.issues.messages.slice(0, 10)));

  assert.equal(bytes.toString('ascii', 0, 4), 'glTF');
  assert.equal(bytes.readUInt32LE(8), bytes.length);
  const end = 20 + bytes.readUInt32LE(12);
  const doc = JSON.parse(bytes.toString('utf8', 20, end));
  assert.equal(doc.buffers.length, 1);
  assert(!('uri' in doc.buffers[0]));
  assert(doc.images.length > 0);
  for (const image of doc.images) {
    assert(!('uri' in image), 'external image');
    assert.equal(image.mimeType, 'image/png');
    const view = doc.bufferViews[image.bufferView];
    const offset = end + 8 + (view.byteOffset ?? 0);
    assert(bytes.subarray(offset, offset + 8).equals(Buffer.from('89504e470d0a1a0a', 'hex')));
  }
  const env = doc.scenes[doc.scene].extras.forge_environment;
  assert(!('hdri_path' in env), 'local HDRI path leaked');
  assert(env.fog_height_falloff > 0 && env.fog_density > 0);
  for (const lens of ['street', 'postcard', 'platform', 'survey']) {
    assert(doc.cameras.some(c => c.name === lens && c.type === 'perspective'));
  }
  const lights = doc.extensions.KHR_lights_punctual.lights;
  for (const kind of ['point', 'spot', 'directional']) {
    assert(lights.some(l => l.type === kind));
  }
  assert(doc.materials.some(m => m.extensions?.KHR_materials_emissive_strength?.emissiveStrength > 1));
  // Check the actual mesh bindings, not just the presence of arbitrary PNGs.
  for (const id of ['gallery', 'station', 'ground', 'tram_number']) {
    const node = doc.nodes.find(n => n.extras?.forge_id === id);
    const primitive = doc.meshes[node.mesh].primitives[0];
    const mat = doc.materials[primitive.material].pbrMetallicRoughness;
    assert(Number.isInteger(primitive.attributes.TEXCOORD_0), id);
    assert(doc.images[doc.textures[mat.baseColorTexture.index].source], id);
  }
  console.log(JSON.stringify({
    meshes: doc.meshes.length, lights: lights.length, cameras: doc.cameras.length,
    embeddedPNGs: doc.images.length, portable: true
  }));
}

main().catch(error => { console.error(error); process.exitCode = 1; });
