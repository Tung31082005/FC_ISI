/**
 * FC_ISI Ground Control Station - 3D Quadcopter Visualizer (Three.js)
 * High-performance WebGL attitude rendering with rotating propellers
 */

class Drone3DVisualizer {
  constructor(containerId) {
    this.container = document.getElementById(containerId);
    this.scene = null;
    this.camera = null;
    this.renderer = null;
    this.droneGroup = null;
    this.propellers = [];
    this.throttle = 0.3; // Base prop speed
    
    // Euler angles in degrees
    this.roll = 0;
    this.pitch = 0;
    this.yaw = 0;

    this.init();
  }

  init() {
    if (!this.container) return;

    const width = this.container.clientWidth || 300;
    const height = this.container.clientHeight || 250;

    // 1. Scene & Camera
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(45, width / height, 0.1, 100);
    this.camera.position.set(0, 3.2, 5.2);
    this.camera.lookAt(0, 0, 0);

    // 2. Renderer
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    this.renderer.setSize(width, height);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.container.appendChild(this.renderer.domElement);

    // 3. Lighting
    const ambientLight = new THREE.AmbientLight(0xffffff, 0.7);
    this.scene.add(ambientLight);

    const dirLight = new THREE.DirectionalLight(0x00f0ff, 1.2);
    dirLight.position.set(5, 10, 7);
    this.scene.add(dirLight);

    const backLight = new THREE.DirectionalLight(0xff3366, 0.8);
    backLight.position.set(-5, -5, -5);
    this.scene.add(backLight);

    // 4. Ground Grid GridHelper
    const grid = new THREE.GridHelper(8, 16, 0x00f0ff, 0x1a263f);
    grid.position.y = -1.2;
    this.scene.add(grid);

    // 5. Build Quadcopter Model
    this.buildDroneModel();

    // 6. Handle Resizing
    window.addEventListener("resize", () => this.onResize());

    // 7. Animation Loop
    this.animate();
  }

  buildDroneModel() {
    this.droneGroup = new THREE.Group();

    // Central Avionics Body (Fuselage)
    const bodyGeo = new THREE.BoxGeometry(0.8, 0.22, 1.1);
    const bodyMat = new THREE.MeshStandardMaterial({
      color: 0x111625,
      metalness: 0.8,
      roughness: 0.2,
      emissive: 0x002233
    });
    const body = new THREE.Mesh(bodyGeo, bodyMat);
    this.droneGroup.add(body);

    // Top Dome / Pixhawk Mount Plate
    const domeGeo = new THREE.CylinderGeometry(0.28, 0.32, 0.12, 16);
    const domeMat = new THREE.MeshStandardMaterial({
      color: 0x00f0ff,
      metalness: 0.9,
      roughness: 0.1,
      emissive: 0x003344
    });
    const dome = new THREE.Mesh(domeGeo, domeMat);
    dome.position.y = 0.14;
    this.droneGroup.add(dome);

    // Heading Arrow (Points Front / +X or -Z)
    const arrowGeo = new THREE.ConeGeometry(0.12, 0.3, 16);
    const arrowMat = new THREE.MeshBasicMaterial({ color: 0x00ff9d });
    const arrow = new THREE.Mesh(arrowGeo, arrowMat);
    arrow.rotation.x = -Math.PI / 2;
    arrow.position.set(0, 0.18, -0.6);
    this.droneGroup.add(arrow);

    // 4 Carbon Fiber Arms (X-Configuration)
    const armGeo = new THREE.CylinderGeometry(0.04, 0.04, 2.2, 12);
    const armMat = new THREE.MeshStandardMaterial({ color: 0x222222, metalness: 0.9, roughness: 0.3 });

    // Arm 1 (Front-Right to Rear-Left)
    const arm1 = new THREE.Mesh(armGeo, armMat);
    arm1.rotation.x = Math.PI / 2;
    arm1.rotation.z = Math.PI / 4;
    this.droneGroup.add(arm1);

    // Arm 2 (Front-Left to Rear-Right)
    const arm2 = new THREE.Mesh(armGeo, armMat);
    arm2.rotation.x = Math.PI / 2;
    arm2.rotation.z = -Math.PI / 4;
    this.droneGroup.add(arm2);

    // 4 Motors & Propellers (Positions: FL, FR, RR, RL)
    const armLength = 0.78;
    const motorPositions = [
      { x: -armLength, z: -armLength, cw: 1, front: true },  // Motor 1: Front-Left (Green)
      { x:  armLength, z: -armLength, cw: -1, front: true }, // Motor 2: Front-Right (Green)
      { x:  armLength, z:  armLength, cw: 1, front: false }, // Motor 3: Rear-Right (Red)
      { x: -armLength, z:  armLength, cw: -1, front: false }  // Motor 4: Rear-Left (Red)
    ];

    const motorGeo = new THREE.CylinderGeometry(0.1, 0.1, 0.15, 16);
    const motorMat = new THREE.MeshStandardMaterial({ color: 0x3a4454, metalness: 0.8 });

    const propGeo = new THREE.BoxGeometry(0.8, 0.015, 0.08);
    const propMat = new THREE.MeshStandardMaterial({
      color: 0x00f0ff,
      transparent: true,
      opacity: 0.85
    });

    motorPositions.forEach((pos, idx) => {
      // Motor Bell
      const motor = new THREE.Mesh(motorGeo, motorMat);
      motor.position.set(pos.x, 0.08, pos.z);
      this.droneGroup.add(motor);

      // LED Nav Light under motor
      const ledGeo = new THREE.SphereGeometry(0.06, 8, 8);
      const ledMat = new THREE.MeshBasicMaterial({ color: pos.front ? 0x00ff9d : 0xff3366 });
      const led = new THREE.Mesh(ledGeo, ledMat);
      led.position.set(pos.x, -0.06, pos.z);
      this.droneGroup.add(led);

      // Propeller
      const prop = new THREE.Mesh(propGeo, propMat);
      prop.position.set(pos.x, 0.18, pos.z);
      this.droneGroup.add(prop);
      this.propellers.push({ mesh: prop, dir: pos.cw });
    });

    this.scene.add(this.droneGroup);
  }

  setOrientationEuler(rollDeg, pitchDeg, yawDeg) {
    this.roll = rollDeg;
    this.pitch = pitchDeg;
    this.yaw = yawDeg;

    if (this.droneGroup) {
      // Convert degrees to radians (Aviation NED -> Three.js Y-up conversion)
      const rollRad = THREE.MathUtils.degToRad(rollDeg);
      const pitchRad = THREE.MathUtils.degToRad(pitchDeg);
      const yawRad = THREE.MathUtils.degToRad(-yawDeg);

      // Create Euler rotation with order YXZ
      const euler = new THREE.Euler(pitchRad, yawRad, -rollRad, 'YXZ');
      this.droneGroup.quaternion.setFromEuler(euler);
    }
  }

  setOrientationQuaternion(w, x, y, z) {
    if (this.droneGroup) {
      // Three.js quaternion mapping
      this.droneGroup.quaternion.set(x, z, -y, w);
    }
  }

  onResize() {
    if (!this.container || !this.renderer || !this.camera) return;
    const width = this.container.clientWidth;
    const height = this.container.clientHeight;
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height);
  }

  animate() {
    requestAnimationFrame(() => this.animate());

    // Spin propellers
    const spinDelta = this.throttle * 0.45;
    this.propellers.forEach((p) => {
      p.mesh.rotation.y += spinDelta * p.dir;
    });

    if (this.renderer && this.scene && this.camera) {
      this.renderer.render(this.scene, this.camera);
    }
  }
}

window.Drone3DVisualizer = Drone3DVisualizer;
