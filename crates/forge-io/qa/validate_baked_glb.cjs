const fs = require('node:fs');
const crypto = require('node:crypto');
const path = require('node:path');
const assert = require('node:assert/strict');
const validator = require('gltf-validator');

async function main() {
  const [file, reportPath, resolution, mode] = process.argv.slice(2);
  assert(file, 'usage: node validate_baked_glb.cjs textured.glb [report.json] [expected-square-resolution] [--require-helio-rig]');
  const b = fs.readFileSync(file);
  const result = await validator.validateBytes(b, { uri: path.basename(file), maxIssues: 0 });
  const artifact_sha256 = crypto.createHash('sha256').update(b).digest('hex');
  if (reportPath) fs.writeFileSync(reportPath, JSON.stringify({ ...result, artifact_sha256 }, null, 2));
  const { numErrors, numWarnings, numInfos, numHints } = result.issues;
  assert.equal(numErrors, 0, JSON.stringify(result.issues.messages));
  assert.equal(numWarnings, 0, JSON.stringify(result.issues.messages));

  assert.equal(b.toString('ascii', 0, 4), 'glTF');
  const jsonEnd = 20 + b.readUInt32LE(12);
  const doc = JSON.parse(b.toString('utf8', 20, jsonEnd));
  const bin = jsonEnd + 8;
  assert.equal(doc.images.length, 4, 'expected Base Color, packed ORM, Normal and Curvature images');
  const fileSignature = Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]);
  const sizes = doc.images.map(image => {
    assert.equal(image.mimeType, 'image/png');
    assert(Number.isInteger(image.bufferView));
    assert(!('uri' in image), 'image is not embedded');
    const view = doc.bufferViews[image.bufferView];
    assert.equal((view.byteOffset ?? 0) % 4, 0);
    const png = b.subarray(bin + (view.byteOffset ?? 0), bin + (view.byteOffset ?? 0) + view.byteLength);
    assert(png.subarray(0, 8).equals(fileSignature));
    assert.equal(png.toString('ascii', 12, 16), 'IHDR');
    const dimensions = [png.readUInt32BE(16), png.readUInt32BE(20)];
    if (resolution) assert.deepEqual(dimensions, [Number(resolution), Number(resolution)]);
    return { name: image.name, dimensions, bytes: view.byteLength };
  });
  let sharedImages;
  for (const mat of doc.materials) {
    assert.deepEqual(mat.pbrMetallicRoughness.baseColorFactor, [1, 1, 1, 1]);
    assert.equal(mat.pbrMetallicRoughness.metallicFactor, 1);
    assert.equal(mat.pbrMetallicRoughness.roughnessFactor, 1);
    assert.equal(mat.pbrMetallicRoughness.metallicRoughnessTexture.index, mat.occlusionTexture.index);
    const refs = [mat.pbrMetallicRoughness.baseColorTexture, mat.pbrMetallicRoughness.metallicRoughnessTexture,
      mat.occlusionTexture, mat.normalTexture];
    const bindings = refs.map(info => {
      assert.equal(info.texCoord ?? 0, 0);
      const image = doc.textures[info.index].source;
      assert(Number.isInteger(image));
      return image;
    });
    if (sharedImages) assert.deepEqual(sharedImages, bindings);
    else sharedImages = bindings;
  }
  let presentation;
  if (mode === '--require-helio-rig') {
    assert.equal(doc.skins.length, 1);
    assert.equal(doc.skins[0].joints.length, 16);
    const clip = doc.animations.find(a => a.name === 'idle_and_scan');
    assert(clip && clip.channels.length > 0);
    presentation = doc.extras.forge3d.previewPose;
    assert.equal(presentation.clip, clip.name);
    assert(Math.abs(presentation.time_seconds - 1.65) < 1e-4);
    for (const node of doc.nodes.filter(n => n.skin === 0)) {
      for (const p of doc.meshes[node.mesh].primitives) {
        const { POSITION, JOINTS_0, WEIGHTS_0 } = p.attributes;
        assert.equal(doc.accessors[POSITION].count, doc.accessors[JOINTS_0].count);
        assert.equal(doc.accessors[POSITION].count, doc.accessors[WEIGHTS_0].count);
      }
    }
  }
  assert.equal(doc.images[doc.extras.forge3d.curvatureImage].name, 'Curvature');
  for (const mesh of doc.meshes) {
    for (const primitive of mesh.primitives) {
      const { POSITION, NORMAL, TEXCOORD_0, TANGENT, COLOR_0 } = primitive.attributes;
      assert.equal(COLOR_0, undefined, 'legacy cavity color must not multiply the baked color');
      for (const a of [NORMAL, TEXCOORD_0, TANGENT]) assert.equal(doc.accessors[a].count, doc.accessors[POSITION].count);
      assert.equal(doc.accessors[TANGENT].type, 'VEC4');
    }
  }
  console.log(JSON.stringify({ version: validator.version(), numErrors, numWarnings, numInfos, numHints, artifact_sha256, presentation, images: sizes,
    packedOrm: { occlusion: 'R', roughness: 'G', metallic: 'B' } }, null, 2));
}

main().catch(e => {
  console.error(e);
  process.exitCode = 1;
});
