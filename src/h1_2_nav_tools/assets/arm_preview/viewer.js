// Three.js 0.170.0 and three-mesh-bvh 0.8.3 from official npm packages; see vendor licenses.
import * as THREE from './vendor/three.module.js';
import { STLLoader } from './vendor/STLLoader.js';
import { OrbitControls } from './vendor/OrbitControls.js';
import { MeshBVH } from './vendor/three-mesh-bvh.module.js';

// These limits mirror JointLimits defaults; a mismatch must fail closed.
const armModels = {
  right: {
    expectedLimits: [[-3.14, 1.57], [-3.4, 0.38], [-3.01, 2.66], [-0.95, 3.18],
      [-2.75, 3.01], [-0.4625, 0.4625], [-1.27, 1.27]],
    links: ['torso_link', 'right_shoulder_pitch_link', 'right_shoulder_roll_link',
      'right_shoulder_yaw_link', 'right_elbow_link', 'right_wrist_roll_link',
      'right_wrist_pitch_link', 'right_wrist_yaw_link'],
    meshes: ['torso_link.STL', 'right_shoulder_pitch_link.STL', 'right_shoulder_roll_link.STL',
      'right_shoulder_yaw_link.STL', 'right_elbow_link.STL', 'right_wrist_roll_link.STL',
      'right_wrist_pitch_link.STL', 'wrist_yaw_link.STL'],
    joints: ['right_shoulder_pitch_joint', 'right_shoulder_roll_joint', 'right_shoulder_yaw_joint',
      'right_elbow_joint', 'right_wrist_roll_joint', 'right_wrist_pitch_joint', 'right_wrist_yaw_joint'],
  },
  left: {
    expectedLimits: [[-3.14, 1.57], [-0.38, 3.4], [-2.66, 3.01], [-0.95, 3.18],
      [-3.01, 2.75], [-0.4625, 0.4625], [-1.27, 1.27]],
    links: ['torso_link', 'left_shoulder_pitch_link', 'left_shoulder_roll_link',
      'left_shoulder_yaw_link', 'left_elbow_link', 'left_wrist_roll_link',
      'left_wrist_pitch_link', 'left_wrist_yaw_link'],
    meshes: ['torso_link.STL', 'left_shoulder_pitch_link.STL', 'left_shoulder_roll_link.STL',
      'left_shoulder_yaw_link.STL', 'left_elbow_link.STL', 'left_wrist_roll_link.STL',
      'left_wrist_pitch_link.STL', 'wrist_yaw_link.STL'],
    joints: ['left_shoulder_pitch_joint', 'left_shoulder_roll_joint', 'left_shoulder_yaw_joint',
      'left_elbow_joint', 'left_wrist_roll_joint', 'left_wrist_pitch_joint', 'left_wrist_yaw_joint'],
  },
};

function vector(value, fallback) {
  const values = (value || fallback).trim().split(/\s+/).map(Number);
  if (values.length !== 3 || values.some(x => !Number.isFinite(x))) throw new Error('URDF 向量无效');
  return values;
}
function transform(object, origin) {
  const xyz = vector(origin?.getAttribute('xyz'), '0 0 0');
  const [roll, pitch, yaw] = vector(origin?.getAttribute('rpy'), '0 0 0');
  object.position.set(...xyz);
  // URDF fixed-axis RPY is Rz(yaw) * Ry(pitch) * Rx(roll).
  object.quaternion.setFromEuler(new THREE.Euler(roll, pitch, yaw, 'ZYX'));
}
function one(root, selector) {
  const result = root.querySelectorAll(selector);
  if (result.length !== 1) throw new Error(`URDF 缺少或重复: ${selector}`);
  return result[0];
}

export async function createArmViewer(container, side = 'right') {
  const model = armModels[side];
  if (!model) throw new Error('手臂侧别无效');
  const {expectedLimits, links, meshes, joints} = model;
  const response = await fetch(new URL('./model/h1_2.urdf', import.meta.url));
  if (!response.ok) throw new Error(`URDF 加载失败 (${response.status})`);
  const xml = new DOMParser().parseFromString(await response.text(), 'application/xml');
  if (xml.querySelector('parsererror')) throw new Error('URDF 解析失败');
  const jointNodes = joints.map((name, i) => {
    const joint = one(xml, `joint[name="${name}"]`);
    if (joint.getAttribute('type') !== 'revolute' ||
        one(joint, 'parent').getAttribute('link') !== links[i] ||
        one(joint, 'child').getAttribute('link') !== links[i + 1]) throw new Error(`URDF 关节链错误: ${name}`);
    const limit = one(joint, 'limit');
    const lower = Number(limit.getAttribute('lower'));
    const upper = Number(limit.getAttribute('upper'));
    if (!limit.hasAttribute('lower') || !limit.hasAttribute('upper') ||
        lower !== expectedLimits[i][0] || upper !== expectedLimits[i][1]) throw new Error(`URDF 关节限位不匹配: ${name}`);
    const axis = new THREE.Vector3(...vector(one(joint, 'axis').getAttribute('xyz'), '1 0 0'));
    if (axis.lengthSq() < 1e-12) throw new Error(`URDF 关节轴无效: ${name}`);
    return { joint, axis: axis.normalize(), limits: [lower, upper] };
  });
  const visualNodes = links.map((name, i) => {
    const visual = one(one(xml, `link[name="${name}"]`), 'visual');
    if (one(visual, 'geometry > mesh').getAttribute('filename') !== `meshes/${meshes[i]}`)
      throw new Error(`URDF 模型资源不匹配: ${name}`);
    return visual;
  });
  const collisionNodes = links.map((name, i) => {
    const link = one(xml, `link[name="${name}"]`);
    const collisions = link.querySelectorAll(':scope > collision');
    // The source URDF has no wrist yaw collision; use its visual as an explicit supplement.
    if (i === 7 && collisions.length === 0) return visualNodes[i];
    if (collisions.length !== 1) throw new Error(`URDF 碰撞几何缺失或重复: ${name}`);
    const mesh = one(collisions[0], 'geometry > mesh');
    if (mesh.getAttribute('filename') !== `meshes/${meshes[i]}`)
      throw new Error(`URDF 碰撞网格不匹配: ${name}`);
    return collisions[0];
  });
  const loader = new STLLoader();
  // Promise.allSettled lets us dispose successful loads if any one mesh fails.
  const loaded = await Promise.allSettled(meshes.map(name => loader.loadAsync(new URL(`./model/meshes/${name}`, import.meta.url).href)));
  if (loaded.some(result => result.status === 'rejected')) {
    loaded.filter(result => result.status === 'fulfilled').forEach(result => result.value.dispose());
    throw new Error('模型网格加载失败');
  }
  const geometries = loaded.map(result => result.value);
  let renderer, controls, resizeObserver, frame;
  const material = new THREE.MeshStandardMaterial({color: 0x98a8ba, metalness: 0.18, roughness: 0.62});
  const dispose = () => {
    cancelAnimationFrame(frame);
    resizeObserver?.disconnect();
    controls?.dispose();
    geometries.forEach(geometry => geometry.dispose());
    material.dispose();
    if (renderer) { renderer.dispose(); renderer.domElement.remove(); }
  };
  try {
    renderer = new THREE.WebGLRenderer({antialias: true});
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setClearColor(0x101b2b);
    Object.assign(renderer.domElement.style, {display: 'block', width: '100%', height: '100%'});
    container.appendChild(renderer.domElement);
    const scene = new THREE.Scene();
    scene.add(new THREE.HemisphereLight(0xffffff, 0x455266, 2));
    const light = new THREE.DirectionalLight(0xffffff, 2);
    light.position.set(1, -2, 3); scene.add(light);
    const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 100);
    camera.up.set(0, 0, 1);
    camera.position.set(1.3, -1.6, 1.0);
    controls = new OrbitControls(camera, renderer.domElement);
    controls.target.set(0, -0.12, 0.23);
    controls.enableDamping = true;
    controls.update();
    const root = new THREE.Group(); scene.add(root);
    const moving = [];
    const collisionMeshes = [];
    let parent = root;
    visualNodes.forEach((visual, i) => {
      if (i > 0) {
        const origin = new THREE.Group(); transform(origin, jointNodes[i - 1].joint.querySelector(':scope > origin'));
        parent.add(origin);
        const rotation = new THREE.Group(); origin.add(rotation); moving.push(rotation); parent = rotation;
      }
      const mesh = new THREE.Mesh(geometries[i], material);
      transform(mesh, visual.querySelector(':scope > origin'));
      const scale = visual.querySelector('geometry > mesh').getAttribute('scale');
      mesh.scale.set(...vector(scale, '1 1 1'));
      parent.add(mesh);
      const collision = new THREE.Mesh(geometries[i], material);
      transform(collision, collisionNodes[i].querySelector(':scope > origin'));
      collision.scale.set(...vector(collisionNodes[i].querySelector('geometry > mesh').getAttribute('scale'), '1 1 1'));
      parent.add(collision); collision.visible = false; collisionMeshes.push(collision);
      geometries[i].boundsTree = new MeshBVH(geometries[i]);
    });
    const matrix = new THREE.Matrix4();
    let current = Array(7).fill(0);
    function applyAngles(angles) {
      moving.forEach((group, i) => group.quaternion.setFromAxisAngle(jointNodes[i].axis, angles[i]));
      root.updateMatrixWorld(true);
    }
    function validate(angles) {
      if (!Array.isArray(angles) || angles.length !== 7 || angles.some((angle, i) =>
        !Number.isFinite(angle) || angle < jointNodes[i].limits[0] || angle > jointNodes[i].limits[1]))
        return '关节角度无效或超出 URDF 限位';
      applyAngles(angles);
      for (let i = 0; i < collisionMeshes.length; i++) {
        for (let j = i + 2; j < collisionMeshes.length; j++) {
          matrix.copy(collisionMeshes[i].matrixWorld).invert().multiply(collisionMeshes[j].matrixWorld);
          if (geometries[i].boundsTree.intersectsGeometry(geometries[j], matrix))
            return `模型自碰撞：${links[i]} / ${links[j]}`;
        }
      }
      return null;
    }
    function checkAngles(angles) {
      try { return validate(angles); } finally { applyAngles(current); }
    }
    function checkTransition(from, to) {
      let error = checkAngles(from) || checkAngles(to);
      if (error) return error;
      const steps = Math.ceil(Math.max(...from.map((angle, i) => Math.abs(to[i] - angle))) / 0.025);
      for (let n = 1; n < steps; n++) {
        error = checkAngles(from.map((angle, i) => angle + (to[i] - angle) * n / steps));
        if (error) return `切换途中：${error}`;
      }
      return null;
    }
    const initialError = checkAngles(current);
    if (initialError) throw new Error(`初始姿态不可用：${initialError}`);
    const resize = () => {
      const width = Math.max(1, container.clientWidth), height = Math.max(1, container.clientHeight);
      renderer.setSize(width, height, false); camera.aspect = width / height; camera.updateProjectionMatrix();
    };
    resizeObserver = new ResizeObserver(resize); resizeObserver.observe(container); resize();
    const animate = () => { controls.update(); renderer.render(scene, camera); frame = requestAnimationFrame(animate); };
    animate();
    return {
      limits: jointNodes.map(node => [...node.limits]),
      initialAngles: [...current],
      checkAngles,
      checkTransition,
      setAngles(angles) {
        const error = checkAngles(angles);
        if (error) throw new Error(error);
        current = [...angles]; applyAngles(current);
      },
      dispose,
    };
  } catch (error) { dispose(); throw error; }
}
