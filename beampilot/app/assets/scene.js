// BeamPilot Three.js scene — Phase 1
// FSD-blue point cloud + chamfered ego box + faint ground grid.
// Ego frame: +Y forward, +X right, +Z up. Camera sits low and behind ego.

import * as THREE from './vendor/three.module.js';

const MAX_POINTS = 500000;
const MAX_RANGE = 150.0;   // must match LIDAR_MAX_RANGE_M in beampilot/core/sensors.py
const SCENE_BG = 0x08080d;

let renderer, scene, camera, egoMesh, cloud, cloudGeo, cloudPositions;
let canvasEl;

// ---------- FSD Blue depth-fade shader ----------

const VERT = `
varying float vDist;
void main() {
  vDist = length(position.xy);
  vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
  float near = clamp(1.0 - vDist / ${MAX_RANGE.toFixed(1)}, 0.0, 1.0);
  gl_PointSize = 1.0 + near * 3.5;
  gl_Position = projectionMatrix * mvPosition;
}
`;

const FRAG = `
varying float vDist;

// HSL → RGB conversion (standard algorithm).
vec3 hsl2rgb(vec3 c) {
  vec3 rgb = clamp(abs(mod(c.x * 6.0 + vec3(0.0, 4.0, 2.0), 6.0) - 3.0) - 1.0, 0.0, 1.0);
  rgb = rgb * rgb * (3.0 - 2.0 * rgb);
  return c.z + c.y * (rgb - 0.5) * (1.0 - abs(2.0 * c.z - 1.0));
}

void main() {
  float near = clamp(1.0 - vDist / ${MAX_RANGE.toFixed(1)}, 0.0, 1.0);
  float L = mix(0.38, 0.90, near);
  vec3 rgb = hsl2rgb(vec3(195.0 / 360.0, 0.95, L));
  float alpha = 0.35 + 0.6 * near;
  vec2 uv = gl_PointCoord - 0.5;
  if (dot(uv, uv) > 0.25) discard;
  gl_FragColor = vec4(rgb, alpha);
}
`;

// ---------- Builders ----------

// Chamfered rectangular block extruded in +Z. width=X, length=Y, height=Z.
function buildChamferedBox(width, length, height, chamfer = 0.15) {
  const w = width / 2;
  const l = length / 2;
  const c = Math.min(chamfer, w * 0.5, l * 0.5);
  const shape = new THREE.Shape();
  shape.moveTo(-w + c, -l);
  shape.lineTo( w - c, -l);
  shape.lineTo( w,     -l + c);
  shape.lineTo( w,      l - c);
  shape.lineTo( w - c,  l);
  shape.lineTo(-w + c,  l);
  shape.lineTo(-w,      l - c);
  shape.lineTo(-w,     -l + c);
  shape.closePath();
  return new THREE.ExtrudeGeometry(shape, {
    depth: height, bevelEnabled: true, bevelSize: 0.04, bevelThickness: 0.04, bevelSegments: 2,
  });
}

// Two-volume car silhouette: lower body + smaller cabin on top, shifted aft.
// Ego frame convention: +Y forward, +X right, +Z up. Geometry sits with
// underside at z=0 so the wheels are on the grid.
function buildEgoMesh() {
  const group = new THREE.Group();

  const bodyMat = new THREE.MeshStandardMaterial({
    color: 0x3a78c4, emissive: 0x0a1a2c, metalness: 0.5, roughness: 0.45,
  });
  const cabinMat = new THREE.MeshStandardMaterial({
    color: 0x254a82, emissive: 0x06102a, metalness: 0.3, roughness: 0.35,
  });
  const lightMat = new THREE.MeshBasicMaterial({ color: 0xfff8d0 });
  const tailMat  = new THREE.MeshBasicMaterial({ color: 0xff4030 });

  // Body: 1.85m wide × 4.5m long × 0.85m tall
  const body = new THREE.Mesh(buildChamferedBox(1.85, 4.5, 0.85, 0.18), bodyMat);
  group.add(body);

  // Cabin: 1.6m wide × 2.3m long × 0.6m tall, shifted slightly aft of body centre
  const cabin = new THREE.Mesh(buildChamferedBox(1.6, 2.3, 0.6, 0.14), cabinMat);
  cabin.position.set(0, -0.25, 0.85);
  group.add(cabin);

  // Headlight pair — small flat discs at the front face of the body
  const headlightGeo = new THREE.CircleGeometry(0.12, 16);
  const hl1 = new THREE.Mesh(headlightGeo, lightMat);
  hl1.position.set(-0.65, 2.26, 0.55);
  hl1.rotation.x = -Math.PI / 2;  // disc normal: +Z → +Y (face out the front of the car)
  const hl2 = hl1.clone();
  hl2.position.x = 0.65;
  group.add(hl1, hl2);

  // Tail-light bar at the rear
  const tailGeo = new THREE.BoxGeometry(1.5, 0.04, 0.1);
  const tail = new THREE.Mesh(tailGeo, tailMat);
  tail.position.set(0, -2.25, 0.55);
  group.add(tail);

  return group;
}

function buildGroundGrid() {
  const grid = new THREE.GridHelper(80, 40, 0x1a3050, 0x0e1a30);
  grid.rotation.x = Math.PI / 2;
  grid.material.transparent = true;
  grid.material.opacity = 0.35;
  return grid;
}

function buildPointCloud() {
  cloudGeo = new THREE.BufferGeometry();
  cloudPositions = new Float32Array(MAX_POINTS * 3);
  cloudGeo.setAttribute('position', new THREE.BufferAttribute(cloudPositions, 3));
  cloudGeo.setDrawRange(0, 0);

  const mat = new THREE.ShaderMaterial({
    vertexShader: VERT,
    fragmentShader: FRAG,
    transparent: true,
    depthWrite: false,
  });
  return new THREE.Points(cloudGeo, mat);
}

// ---------- Public API ----------

export function init(canvas) {
  canvasEl = canvas;
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: false });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.setClearColor(SCENE_BG);
  resize();

  scene = new THREE.Scene();

  // Z-up world; camera up = +Z. Low chase-cam angle.
  camera = new THREE.PerspectiveCamera(55, canvas.clientWidth / canvas.clientHeight, 0.1, 300);
  camera.up.set(0, 0, 1);
  camera.position.set(0, -20, 6);
  camera.lookAt(0, 8, 1.5);

  // Lights
  const ambient = new THREE.AmbientLight(0xffffff, 0.4);
  const dir = new THREE.DirectionalLight(0xffffff, 0.8);
  dir.position.set(5, -10, 12);
  scene.add(ambient, dir);

  // Static scene elements
  scene.add(buildGroundGrid());
  egoMesh = buildEgoMesh();
  scene.add(egoMesh);

  // Cloud
  cloud = buildPointCloud();
  scene.add(cloud);

  // Render loop
  window.addEventListener('resize', resize);
  renderer.setAnimationLoop(render);
}

function resize() {
  if (!renderer || !canvasEl) return;
  const w = canvasEl.clientWidth;
  const h = canvasEl.clientHeight;
  renderer.setSize(w, h, false);
  if (camera) {
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
}

function render() {
  renderer.render(scene, camera);
}

export function updateCloud(float32Array) {
  if (!cloudGeo) return;
  const n = Math.min(Math.floor(float32Array.length / 3), MAX_POINTS);
  cloudPositions.set(float32Array.subarray(0, n * 3));
  cloudGeo.setDrawRange(0, n);
  cloudGeo.attributes.position.needsUpdate = true;
}

export function clearCloud() {
  if (!cloudGeo) return;
  cloudGeo.setDrawRange(0, 0);
  cloudGeo.attributes.position.needsUpdate = true;
}

export function updateEgoState(_snap) {
  // Phase 1: ego is static at origin; world flows around it. Reserved for
  // Phase 2+ where camera tilt during turns might use ego heading deltas.
}
