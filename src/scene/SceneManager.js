/**
 * SceneManager.js — Three.js сцена: рендерер, камера, OrbitControls (ротирање,
 * зумирање, поместување), светла, подлога со мрежа и ознаки (CSS2D).
 *
 * Координати: роботот користи Z нагоре и милиметри (Craig конвенција);
 * Three.js користи Y нагоре и ние работиме во метри. Затоа целиот робот е во
 * група `robotRoot` со rotation.x = −90° и scale = 0.001, па сите кинематички
 * пресметки остануваат во „роботски“ координати без конверзии.
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { CSS2DRenderer } from 'three/addons/renderers/CSS2DRenderer.js';

export class SceneManager {
  constructor(container, bus) {
    this.container = container;
    this.bus = bus;
    this.callbacks = [];

    this.renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    container.appendChild(this.renderer.domElement);

    this.labelRenderer = new CSS2DRenderer();
    Object.assign(this.labelRenderer.domElement.style, { position: 'absolute', inset: '0', pointerEvents: 'none' });
    container.appendChild(this.labelRenderer.domElement);

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#e6ebf0');

    this.camera = new THREE.PerspectiveCamera(38, 1, 0.005, 20);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.12;
    this.controls.screenSpacePanning = true;
    this.controls.minDistance = 0.08;
    this.controls.maxDistance = 3;
    this.setView('iso');

    // светла
    this.scene.add(new THREE.HemisphereLight('#ffffff', '#8a96a3', 1.6));
    const key = new THREE.DirectionalLight('#ffffff', 2.2);
    key.position.set(0.6, 1.0, 0.5);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    Object.assign(key.shadow.camera, { left: -0.5, right: 0.5, top: 0.5, bottom: -0.5, near: 0.1, far: 3 });
    key.shadow.bias = -0.0004;
    this.scene.add(key);
    const fill = new THREE.DirectionalLight('#dfe8ff', 0.7);
    fill.position.set(-0.6, 0.4, -0.5);
    this.scene.add(fill);

    // подлога: сенка + мрежа (1 cm / 5 cm), со ознаки по оските
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(3, 3), new THREE.ShadowMaterial({ opacity: 0.16 }));
    floor.rotation.x = -Math.PI / 2;
    floor.receiveShadow = true;
    this.scene.add(floor);
    this.gridGroup = new THREE.Group();
    const fine = new THREE.GridHelper(1.0, 100, '#d3dae2', '#d3dae2');
    const coarse = new THREE.GridHelper(1.0, 20, '#aeb8c4', '#aeb8c4');
    fine.position.y = 0.0002; coarse.position.y = 0.0004;
    this.gridGroup.add(fine, coarse);
    this.scene.add(this.gridGroup);

    // робот во „роботски“ координати (Z нагоре, mm)
    this.robotRoot = new THREE.Group();
    this.robotRoot.rotation.x = -Math.PI / 2;
    this.robotRoot.scale.setScalar(0.001);
    this.scene.add(this.robotRoot);

    // Исцртување по потреба: сцената се рендерира само додека нешто се менува (настан, глушец,
    // камера, промена на големина) и уште кратко потоа; во мирување графичката картичка не работи.
    this.awakeUntil = 0;
    this.frames = 0;
    this.wake(3000);
    bus.onAny(() => this.wake());
    this.controls.addEventListener('change', () => this.wake());
    for (const ev of ['pointerdown', 'pointermove', 'pointerup', 'wheel', 'keydown']) window.addEventListener(ev, () => this.wake(), { passive: true });
    document.addEventListener('visibilitychange', () => this.wake());

    this.clock = new THREE.Clock();
    this.resize = this.resize.bind(this);
    new ResizeObserver(this.resize).observe(container);
    this.resize();
    this.loop = this.loop.bind(this);
    this.running = true;
    this.renderer.setAnimationLoop(this.loop);
  }

  /** Предефинирани погледи (во метри, Three.js координати). */
  setView(name) {
    const target = new THREE.Vector3(0.12, 0.13, 0);
    const views = {
      iso: [0.62, 0.42, 0.62],
      front: [0.75, 0.16, 0.0],
      side: [0.12, 0.18, 0.78],
      top: [0.13, 0.95, 0.0001],
    };
    const p = views[name] || views.iso;
    this.camera.position.set(...p);
    this.controls.target.copy(target);
    this.controls.update();
  }

  resize() {
    const w = this.container.clientWidth || 1, h = this.container.clientHeight || 1;
    this.renderer.setSize(w, h);
    this.labelRenderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.wake();
  }

  /** Сцената се исцртува уште најмалку ms милисекунди. */
  wake(ms = 1000) { this.awakeUntil = Math.max(this.awakeUntil, performance.now() + ms); }

  onFrame(cb) { this.callbacks.push(cb); }

  loop() {
    const dt = Math.min(0.05, this.clock.getDelta());
    for (const cb of this.callbacks) cb(dt);
    this.controls.update();
    if (performance.now() > this.awakeUntil) return;
    this.renderer.render(this.scene, this.camera);
    this.labelRenderer.render(this.scene, this.camera);
    this.frames++;
  }

  /** Претвора точка од роботски (mm, Z нагоре) во светски Three.js координати. */
  robotToWorld(p) {
    return new THREE.Vector3(p[0], p[1], p[2]).applyMatrix4(this.robotRoot.matrixWorld);
  }

  /** Обратно: Three.js светска точка -> роботски mm. */
  worldToRobot(v) {
    const inv = this.robotRoot.matrixWorld.clone().invert();
    const r = v.clone().applyMatrix4(inv);
    return [r.x, r.y, r.z];
  }

  screenshot() { return this.renderer.domElement.toDataURL('image/png'); }
}
