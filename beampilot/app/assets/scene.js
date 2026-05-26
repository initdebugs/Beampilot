// BeamPilot Three.js scene — Phase 3
// FSD-blue point cloud + chamfered ego box + faint ground grid.
// Ego frame: +Y forward, +X right, +Z up. Camera sits low and behind ego.

import * as THREE from './vendor/three.module.js';

const MAX_POINTS = 500000;
const MAX_RANGE = 150.0;   // must match LIDAR_MAX_RANGE_M in beampilot/core/sensors.py
const SCENE_BG = 0x08080d;

let renderer, scene, camera, egoMesh, cloud, cloudGeo, cloudPositions;
let canvasEl;
let laneGroup;
let currentEgoPos = [0, 0, 0];
let currentEgoHeading = 0;
let lastLanesJson = null;

let currentLidarOpacity = 0.8;
let currentRoadOpacity = 0.6;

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
uniform float uOpacity;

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
  float alpha = (0.35 + 0.6 * near) * uOpacity;
  vec2 uv = gl_PointCoord - 0.5;
  if (dot(uv, uv) > 0.25) discard;
  gl_FragColor = vec4(rgb, alpha);
}
`;

// ---------- Lane Shaders (Distance Fade) ----------

const LANE_VERT = `
varying float vDist;
void main() {
  vec4 worldPos = modelMatrix * vec4(position, 1.0);
  vDist = length(worldPos.xy);
  gl_Position = projectionMatrix * viewMatrix * worldPos;
}
`;

const LANE_FRAG = `
varying float vDist;
uniform vec3 uColor;
uniform float uOpacity;
void main() {
  float near = clamp(1.0 - vDist / ${MAX_RANGE.toFixed(1)}, 0.0, 1.0);
  gl_FragColor = vec4(uColor, uOpacity * near);
}
`;

// ---------- Helpers ----------

/**
 * Transform a world-coordinate point into the ego-relative frame.
 * Ego frame: +Y forward, +X right, +Z up.
 */
function worldToEgo(pos, egoPos, egoHeading) {
  const dx = pos.x - egoPos[0];
  const dy = pos.y - egoPos[1];
  const dz = pos.z - egoPos[2];

  const theta = Math.PI / 2.0 - egoHeading;
  const cosT = Math.cos(theta);
  const sinT = Math.sin(theta);

  return new THREE.Vector3(
    dx * cosT - dy * sinT,
    dx * sinT + dy * cosT,
    dz
  );
}

// ---------- Builders ----------

function buildEgoMesh() {
  // 2D chamfered footprint, ~2m wide × 4.5m long, then extruded 1.4m up.
  const w = 1.0, l = 2.25, c = 0.3;  // half-extents and chamfer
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

  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: 1.4, bevelEnabled: true, bevelSize: 0.08, bevelThickness: 0.05, bevelSegments: 2,
  });
  // The shape is defined in XY; extruding it creates depth in Z.
  // It is already in our +Z up convention, so no rotation is needed.
  geo.translate(0, 0, 0);

  const mat = new THREE.MeshStandardMaterial({
    color: 0x3a78c4, emissive: 0x0a1a2c, metalness: 0.4, roughness: 0.55,
  });
  return new THREE.Mesh(geo, mat);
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
    uniforms: {
      uOpacity: { value: currentLidarOpacity }
    },
    transparent: true,
    depthWrite: false,
  });
  return new THREE.Points(cloudGeo, mat);
}

// ---------- Public API ----------

export function updateOpacities(lidar, road) {
  currentLidarOpacity = lidar;
  currentRoadOpacity = road;

  if (cloud && cloud.material.uniforms) {
    cloud.material.uniforms.uOpacity.value = lidar;
  }

  if (laneGroup) {
    laneGroup.children.forEach(mesh => {
      if (mesh.material && mesh.material.uniforms && mesh.material.uniforms.uOpacity) {
        mesh.material.uniforms.uOpacity.value = road;
      }
    });
  }
}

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

  // Lanes
  laneGroup = new THREE.Group();
  scene.add(laneGroup);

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

const _tempPos = new THREE.Vector3();
const _up = new THREE.Vector3(0, 0, 1);

function render() {
  // High-speed synchronization: transform laneGroup (World) to Ego frame.
  // Ego frame: +Y forward, +X right, +Z up.
  // World heading=0 is +X. Theta = pi/2 - heading aligns World +Y with Ego +Y.
  const theta = Math.PI / 2.0 - currentEgoHeading;
  laneGroup.rotation.z = theta;

  _tempPos.set(-currentEgoPos[0], -currentEgoPos[1], -currentEgoPos[2]);
  _tempPos.applyAxisAngle(_up, theta);
  laneGroup.position.copy(_tempPos);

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

export function updateLanes(lanes) {
  if (!laneGroup) return;

  // Optimization: Check if data actually changed
  const lanesJson = JSON.stringify(lanes);
  if (lanesJson === lastLanesJson) return;
  lastLanesJson = lanesJson;

  // 1. Dispose of existing resources
  while (laneGroup.children.length > 0) {
    const mesh = laneGroup.children[0];
    if (mesh.geometry) mesh.geometry.dispose();
    if (mesh.material) {
      if (Array.isArray(mesh.material)) {
        mesh.material.forEach(m => m.dispose());
      } else {
        mesh.material.dispose();
      }
    }
    laneGroup.remove(mesh);
  }

  lanes.forEach(lane => {
    if (!lane.points || lane.points.length < 2) return;
    const pts = lane.points.map(p => new THREE.Vector3(...p));

    // 2. Smooth the polyline
    const curve = new THREE.CatmullRomCurve3(pts);
    
    // 3. Create ribbon geometry (flattened tube)
    const width = lane.width || 0.15;
    const radius = width / 2;
    const geo = new THREE.TubeGeometry(curve, Math.max(2, pts.length * 2), radius, 4, false);
    
    // Flatten Z (up) to 0.01m thickness. Tube diameter is 'width', so scale is 0.01 / width.
    geo.scale(1, 1, 0.01 / width);

    // 4. Material with distance fade
    const mat = new THREE.ShaderMaterial({
      uniforms: {
        uColor: { value: new THREE.Color(lane.color || "#ffffff") },
        uOpacity: { value: currentRoadOpacity }
      },
      vertexShader: LANE_VERT,
      fragmentShader: LANE_FRAG,
      transparent: true,
      depthWrite: false
    });

    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.z = 0.05; // Lift above road to prevent z-fighting
    laneGroup.add(mesh);
  });
}

export function updateEgoState(msg) {
  if (msg.ego_pos) currentEgoPos = msg.ego_pos;
  if (msg.ego_heading) currentEgoHeading = msg.ego_heading;
}
