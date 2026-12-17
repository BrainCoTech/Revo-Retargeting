import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

function unpack(data, Type) {
  return new Type(Uint8Array.from(atob(data), c => c.charCodeAt(0)).buffer);
}

function place(object, local) {
  object.position.fromArray(local.position);
  object.quaternion.fromArray(local.rotation);
  return object;
}

function hand(model, meshes, color) {
  const scene = new THREE.Scene();
  scene.add(new THREE.HemisphereLight(0xffffff, 0xd5d8e0, 1.52));
  const key = new THREE.DirectionalLight(0xfffaf5, 2.25);
  key.position.set(2, -1, 3);
  const rim = new THREE.DirectionalLight(0xf3faff, 1.8);
  rim.position.set(-1, 2, 1);
  scene.add(key, rim);
  const bodies = [scene], joints = [], pads = [];
  for (const body of model.bodies) {
    const node = place(new THREE.Group(), body);
    bodies[body.parent].add(node);
    bodies.push(node);
    if (body.joint !== undefined) {
      joints.push({ node, base: node.quaternion.clone(), index: body.joint,
                    axis: new THREE.Vector3().fromArray(body.axis) });
    }
  }
  const material = (color, metalness) => new THREE.MeshStandardMaterial({ color, metalness, roughness: .52 });
  const shell = material(0xb2bdc9, .35), rubber = material(0x3c4756, .09);
  const highlight = material(color, .15);
  model.meshes.forEach((m, i) => {
    const name = model.bodies[m.body - 1].name;
    const base = /rubber|touch|base_link/.test(name) ? rubber : shell;
    const part = place(new THREE.Mesh(meshes[i], base), m);
    bodies[m.body].add(part);
    if (/_DIP_|_tip_/i.test(name)) pads.push({ part, name, base });
  });
  return {
    scene,
    pose(q) {
      for (const j of joints) {
        j.node.quaternion.copy(j.base);
        j.node.rotateOnAxis(j.axis, q[j.index]);
      }
    },
    select(finger) {
      const selected = ['index', 'middle', 'ring', 'little'][finger];
      for (const {part, name, base} of pads) {
        part.material = name.includes('_thumb_') || name.includes('_' + selected + '_') ? highlight : base;
      }
    },
  };
}

export function hands(canvas, data) {
  const model = data.geometry;
  const meshes = model.meshes.map(mesh => {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(unpack(mesh.vertices, Float32Array), 3));
    geometry.setIndex(new THREE.BufferAttribute(unpack(mesh.indices, Uint32Array), 1));
    geometry.computeVertexNormals();
    return geometry;
  });
  const pair = [hand(model, meshes, 0x307bd6), hand(model, meshes, 0xe16f32)];
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
  renderer.setScissorTest(true);
  const camera = new THREE.OrthographicCamera(-1, 1, 1, -1, .001, 3);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, canvas);
  controls.minZoom = .4;
  controls.maxZoom = 8;
  const sign = data.side === 'right' ? 1 : -1;
  function draw() {
    const w = Math.floor(canvas.clientWidth / 2), h = canvas.clientHeight;
    pair.forEach(({scene}, i) => {
      renderer.setScissor(i*w, 0, w, h);
      renderer.setViewport(i*w, 0, w, h);
      renderer.render(scene, camera);
    });
  }
  function resize() {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    const aspect = w / (2*h), extent = Math.max(.132, .118/aspect);
    camera.top = extent;
    camera.bottom = -extent;
    camera.right = extent * aspect;
    camera.left = -camera.right;
    camera.updateProjectionMatrix();
    draw();
  }
  function view(x, y, z) {
    camera.zoom = 1;
    camera.updateProjectionMatrix();
    controls.target.set(.025, .025*sign, .115);
    camera.position.set(x, y*sign, z).add(controls.target);
    controls.update();
    draw();
  }
  controls.addEventListener('change', draw);
  document.getElementById('palm').onclick = () => view(.5, 0, 0);
  document.getElementById('lateral').onclick = () => view(0, .5, 0);
  const reset = () => view(.43, .27, .09);
  document.getElementById('reset').onclick = reset;
  new ResizeObserver(resize).observe(canvas);
  reset();
  resize();
  return (frame, finger) => {
    pair[0].pose(frame.a.q);
    pair[1].pose(frame.b.q);
    for (const hand of pair) hand.select(finger);
    draw();
  };
}
