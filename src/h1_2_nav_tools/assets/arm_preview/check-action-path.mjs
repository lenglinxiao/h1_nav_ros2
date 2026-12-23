// Server-side check of the same URDF torso/arm collision meshes used by the viewer.
import {readFileSync} from 'node:fs';
import {Euler, Matrix4, Quaternion, Vector3} from './vendor/three.module.js';
import {STLLoader} from './vendor/STLLoader.js';
import {MeshBVH} from './vendor/three-mesh-bvh.module.js';

const {geometry, joints, poses} = JSON.parse(readFileSync(0, 'utf8'));
const loader = new STLLoader();
const matrixAt = ({xyz, rpy}, scale = [1, 1, 1]) => new Matrix4().compose(
  new Vector3(...xyz),
  new Quaternion().setFromEuler(new Euler(...rpy, 'ZYX')),
  new Vector3(...scale),
);
const shapes = geometry.map(node => {
  const buffer = readFileSync(node.mesh);
  const triangles = loader.parse(buffer.buffer.slice(buffer.byteOffset, buffer.byteOffset + buffer.byteLength));
  triangles.boundsTree = new MeshBVH(triangles);
  return {triangles, transform: matrixAt(node, node.scale), name: node.name};
});
const axes = joints.map(joint => new Vector3(...joint.axis).normalize());
const origins = joints.map(joint => matrixAt(joint));
const rotation = new Matrix4();
const link = new Matrix4();
const relative = new Matrix4();
const collisionTransforms = shapes.map(() => new Matrix4());

function collidingPair(pose) {
  link.identity();
  for (let index = 0; index < shapes.length; index++) {
    if (index) {
      link.multiply(origins[index - 1]).multiply(rotation.makeRotationAxis(axes[index - 1], pose[index - 1]));
    }
    collisionTransforms[index].copy(link).multiply(shapes[index].transform);
  }
  for (let left = 0; left < shapes.length; left++) {
    for (let right = left + 2; right < shapes.length; right++) {
      relative.copy(collisionTransforms[left]).invert().multiply(collisionTransforms[right]);
      if (shapes[left].triangles.boundsTree.intersectsGeometry(shapes[right].triangles, relative)) {
        return [shapes[left].name, shapes[right].name];
      }
    }
  }
  return null;
}

function check() {
  const initialPair = collidingPair(poses[0]);
  if (initialPair) return {collision: [0, ...initialPair]};
  for (let index = 1; index < poses.length; index++) {
    const from = poses[index - 1];
    const to = poses[index];
    const count = Math.max(1, Math.ceil(Math.max(...to.map((angle, i) => Math.abs(angle - from[i]))) / 0.025));
    for (let step = 1; step <= count; step++) {
      const mix = step / count;
      const pair = collidingPair(from.map((angle, i) => angle + (to[i] - angle) * mix));
      if (pair) return {collision: [index, ...pair]};
    }
  }
  return {clear: true};
}

console.log(JSON.stringify(check()));
