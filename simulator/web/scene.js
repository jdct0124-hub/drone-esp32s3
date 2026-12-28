// Vista 3D con three.js. El modelo se arma en ejes del cuerpo FRD y se
// ubica con la matriz NED -> three (x = este, y = arriba, z = sur).

const TRAIL_POINTS = 800;
const ARM = 0.0795;

export async function createScene(container) {
  const THREE = await import('three');
  const { OrbitControls } = await import('three/addons/controls/OrbitControls.js');

  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x9cc3e6);
  scene.fog = new THREE.Fog(0x9cc3e6, 60, 220);
  scene.add(new THREE.HemisphereLight(0xdfefff, 0x3b4d2a, 1.1));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(20, 40, 10);
  scene.add(sun);

  // Suelo, cuadricula de 1 m, pista y postes de referencia (dan sensacion de altura).
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(500, 500),
    new THREE.MeshLambertMaterial({ color: 0x5d7a3f }));
  ground.rotation.x = -Math.PI / 2;
  scene.add(ground);
  const grid = new THREE.GridHelper(100, 100, 0x3c5228, 0x4d6834);
  grid.position.y = 0.002;
  scene.add(grid);
  const pad = new THREE.Mesh(new THREE.CircleGeometry(0.6, 40),
    new THREE.MeshLambertMaterial({ color: 0x2b2f36 }));
  pad.rotation.x = -Math.PI / 2;
  pad.position.y = 0.004;
  scene.add(pad);
  const north = new THREE.Mesh(new THREE.ConeGeometry(0.15, 0.4, 3),
    new THREE.MeshLambertMaterial({ color: 0xd04040 }));
  north.rotation.x = -Math.PI / 2;
  north.position.set(0, 0.01, -0.9);
  scene.add(north);
  const poleMat = new THREE.MeshLambertMaterial({ color: 0xe8e2d0 });
  for (let i = 0; i < 16; i++) {
    const a = (i / 16) * Math.PI * 2, r = 12 + (i % 3) * 9;
    const hgt = 2 + (i % 4) * 1.5;
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.08, hgt, 8), poleMat);
    pole.position.set(Math.cos(a) * r, hgt / 2, Math.sin(a) * r);
    scene.add(pole);
  }

  const drone = buildDrone(THREE);
  drone.group.matrixAutoUpdate = false;
  scene.add(drone.group);

  const shadow = new THREE.Mesh(new THREE.CircleGeometry(0.16, 24),
    new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.35 }));
  shadow.rotation.x = -Math.PI / 2;
  scene.add(shadow);

  const trailGeo = new THREE.BufferGeometry();
  const trailPos = new Float32Array(TRAIL_POINTS * 3);
  trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPos, 3));
  trailGeo.setDrawRange(0, 0);
  const trail = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0xffd060 }));
  scene.add(trail);
  let trailCount = 0;
  let lastTrail = null;

  const camera = new THREE.PerspectiveCamera(60, 1, 0.05, 1000);
  camera.position.set(0, 1.6, 5);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enabled = false;
  let camMode = 'chase';

  function resize() {
    const w = container.clientWidth, h = container.clientHeight;
    renderer.setSize(w, h);
    camera.aspect = w / Math.max(h, 1);
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(container);
  resize();

  const M = new THREE.Matrix4();
  const target = new THREE.Vector3();
  let propAngle = 0;
  let lastT = performance.now();

  function update(s) {
    const [n, e, d] = s.pos;
    const [qw, qx, qy, qz] = s.quat;
    // R: cuerpo FRD -> NED
    const R = [
      [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy)],
      [2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx)],
      [2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy)],
    ];
    // three = P * ned, con P = [[0,1,0],[0,0,-1],[-1,0,0]]
    const T = [R[1], R[2].map((v) => -v), R[0].map((v) => -v)];
    M.set(T[0][0], T[0][1], T[0][2], e,
      T[1][0], T[1][1], T[1][2], -d,
      T[2][0], T[2][1], T[2][2], -n,
      0, 0, 0, 1);
    drone.group.matrix.copy(M);
    drone.group.matrixWorldNeedsUpdate = true;

    const now = performance.now();
    const dt = (now - lastT) / 1000;
    lastT = now;
    const meanRpm = s.rpm.reduce((a, b) => a + b, 0) / 4;
    propAngle += Math.min(meanRpm / 60, 12) * dt * Math.PI * 2;
    drone.props.forEach((p, i) => {
      p.rotation.z = (drone.spin[i] > 0 ? 1 : -1) * propAngle;
      p.material.opacity = 0.35 + 0.5 * Math.min(1, s.rpm[i] / (s.rpm_max * 0.5));
    });

    const alt = -d;
    shadow.position.set(e, 0.006, -n);
    const sc = 1 + Math.min(alt, 20) * 0.08;
    shadow.scale.set(sc, sc, sc);
    shadow.material.opacity = Math.max(0.08, 0.4 - alt * 0.02);

    target.set(e, -d, -n);
    if (!lastTrail || lastTrail.distanceTo(target) > 0.15) {
      if (trailCount >= TRAIL_POINTS) {
        trailPos.copyWithin(0, 3);
        trailCount = TRAIL_POINTS - 1;
      }
      trailPos.set([target.x, target.y, target.z], trailCount * 3);
      trailCount++;
      trailGeo.setDrawRange(0, trailCount);
      trailGeo.attributes.position.needsUpdate = true;
      lastTrail = target.clone();
    }

    placeCamera(s.euler[2]);
    renderer.render(scene, camera);
  }

  function placeCamera(yawDeg) {
    if (camMode === 'free') {
      controls.target.copy(target);
      controls.update();
      return;
    }
    if (camMode === 'chase') {
      const yaw = (yawDeg * Math.PI) / 180;
      // Detras del dron segun su rumbo: adelante en NED = (cos, sin) -> three (sin, -cos)
      const want = new THREE.Vector3(target.x - Math.sin(yaw) * 2.6, target.y + 1.0, target.z + Math.cos(yaw) * 2.6);
      want.y = Math.max(want.y, 0.3);
      camera.position.lerp(want, 0.08);
    } else if (camMode === 'fixed') {
      camera.position.set(0, 1.7, 6);
    } else if (camMode === 'top') {
      camera.position.set(target.x, target.y + 12, target.z + 0.01);
    }
    camera.lookAt(target);
  }

  function setCamera(mode) {
    camMode = mode;
    controls.enabled = mode === 'free';
    if (mode === 'free') camera.position.set(target.x + 3, target.y + 2, target.z + 3);
  }

  function clearTrail() {
    trailCount = 0;
    lastTrail = null;
    trailGeo.setDrawRange(0, 0);
  }

  return { update, setCamera, clearTrail };
}

function buildDrone(THREE) {
  const group = new THREE.Group();
  const carbon = new THREE.MeshLambertMaterial({ color: 0x22262c });
  const bodyMat = new THREE.MeshLambertMaterial({ color: 0x3a4250 });
  const nose = new THREE.MeshLambertMaterial({ color: 0xd04040 });

  const body = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.045, 0.035), bodyMat);
  body.position.z = -0.02;
  group.add(body);
  const noseMesh = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.03, 0.02), nose);
  noseMesh.position.set(0.065, 0, -0.025);
  group.add(noseMesh);

  const motors = [[-1, 1], [1, 1], [-1, -1], [1, -1]];
  const spin = [-1, 1, 1, -1];
  const props = [];
  for (let i = 0; i < 4; i++) {
    const [sx, sy] = motors[i];
    const len = Math.hypot(ARM, ARM) * 1.02;
    const arm = new THREE.Mesh(new THREE.BoxGeometry(len, 0.016, 0.006), carbon);
    arm.position.set((sx * ARM) / 2, (sy * ARM) / 2, 0);
    arm.rotation.z = Math.atan2(sy, sx);
    group.add(arm);

    const bell = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.02, 16),
      new THREE.MeshLambertMaterial({ color: sx > 0 ? 0xd04040 : 0x707a88 }));
    bell.rotation.x = Math.PI / 2;
    bell.position.set(sx * ARM, sy * ARM, -0.012);
    group.add(bell);

    // Helice: disco translucido + 3 palas (se ven girar a pocas rpm).
    const propGroup = new THREE.Group();
    propGroup.position.set(sx * ARM, sy * ARM, -0.026);
    const disc = new THREE.Mesh(new THREE.CircleGeometry(0.0635, 32),
      new THREE.MeshBasicMaterial({ color: spin[i] > 0 ? 0x79c0ff : 0xffa657, transparent: true, opacity: 0.4, side: THREE.DoubleSide }));
    propGroup.add(disc);
    const bladeMat = new THREE.MeshBasicMaterial({ color: 0x111111, side: THREE.DoubleSide });
    for (let b = 0; b < 3; b++) {
      const blade = new THREE.Mesh(new THREE.PlaneGeometry(0.06, 0.01), bladeMat);
      blade.position.x = 0.03;
      const holder = new THREE.Group();
      holder.rotation.z = (b * Math.PI * 2) / 3;
      holder.add(blade);
      propGroup.add(holder);
    }
    group.add(propGroup);
    props.push(Object.assign(propGroup, { material: disc.material }));
  }
  return { group, props, spin };
}
