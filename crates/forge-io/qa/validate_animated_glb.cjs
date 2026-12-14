// Run with NODE_PATH=<gltf-validator installation>/node_modules.
const fs = require('node:fs');
const path = require('node:path');
const validator = require('gltf-validator');
const assert = require('node:assert/strict');
(async () => {
    const [file, reportFile, expectedSize] = process.argv.slice(2);
    if (!file || !reportFile) throw new Error('usage: node validate_animated_glb.cjs input.glb report.json [texture-size]');
    const data = fs.readFileSync(file);
    const report = await validator.validateBytes(new Uint8Array(data), { uri: path.basename(file), maxIssues: 0 });
    const document = JSON.parse(data.subarray(20, 20 + data.readUInt32LE(12)).toString('utf8'));
    const bin0 = 20 + data.readUInt32LE(12) + 8;
    const metadata = document.extras?.forge3d;
    const gltfPaint = metadata?.paintLayers ?? undefined;
    const textureSlots = document.materials?.map(m => [
        m.pbrMetallicRoughness?.baseColorTexture,
        m.pbrMetallicRoughness?.metallicRoughnessTexture,
        m.normalTexture,
        m.occlusionTexture,
    ].filter(Boolean).map(t => document.textures[t.index].source)) ?? [];
    const imageSizes = Array.from(new Set(textureSlots.flat()), id => {
        const view = document.bufferViews[document.images[id].bufferView], offset = bin0 + (view.byteOffset ?? 0);
        assert.equal(data.subarray(offset, offset + 8).toString('hex'), '89504e470d0a1a0a');
        return [data.readUInt32BE(offset + 16), data.readUInt32BE(offset + 20)];
    });
    const facts = {
        bytes: data.length,
        sha256: require('node:crypto').createHash('sha256').update(data).digest('hex'),
        nativeAnimations: document.animations?.map(a => ({name:a.name, modes:a.samplers?.map(s => s.interpolation), channels:a.channels?.length})) ?? [],
        joints: document.skins?.map(s => s.joints.length) ?? [],
        textureSetSizes: imageSizes,
        editableCurveClips: metadata?.authoredCurves?.map(c => c.name) ?? [],
        editablePaintLayers: gltfPaint?.layers?.map(p => p.layer.id) ?? [],
    };
    fs.writeFileSync(reportFile, JSON.stringify({ validator: report, facts }, null, 2)+'\n');
    console.log(JSON.stringify({ errors:report.issues.numErrors, warnings:report.issues.numWarnings, infos:report.issues.numInfos, facts }));
    assert.equal(report.issues.numErrors, 0);
    assert.equal(report.issues.numWarnings, 0);
    if (expectedSize) {
        assert.ok(imageSizes.length >= 3 && textureSlots.every(i => i.length === 4));
        assert.ok(imageSizes.every(([w,h]) => w === Number(expectedSize) && h === Number(expectedSize)));
    }
})().catch(e => { console.error(e.message); process.exitCode = 1; });
