// Offline helper. Install meshoptimizer@1.3.0 in a directory on NODE_PATH.
import { readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import { pathToFileURL } from 'node:url';

const require = createRequire(import.meta.url);
const { MeshoptSimplifier } = await import(pathToFileURL(require.resolve('meshoptimizer')));
await MeshoptSimplifier.ready;

const input = readFileSync(0);
const vertexCount = input.readUInt32LE(0);
const indexCount = input.readUInt32LE(4);
const positions = new Float32Array(vertexCount * 3);
const indices = new Uint32Array(indexCount);
Buffer.from(positions.buffer).set(input.subarray(8, 8 + positions.byteLength));
const indexOffset = 8 + positions.byteLength;
Buffer.from(indices.buffer).set(input.subarray(indexOffset, indexOffset + indices.byteLength));
const locks = input.subarray(indexOffset + indices.byteLength);
const target = Math.min(indexCount, Number(process.argv[2]) * 3);
const tolerance = Number(process.argv[3]);
const [result, error] = MeshoptSimplifier.simplifyWithAttributes(
    indices, positions, 3, new Float32Array(), 0, [], locks,
    target, tolerance, ['ErrorAbsolute', 'LockBorder'],
);
process.stderr.write(String(error));
process.stdout.write(Buffer.from(result.buffer, result.byteOffset, result.byteLength));
