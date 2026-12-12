/* Three.js is served locally; the control station has no CDN dependency. */
import * as THREE from "/vendor/three/three.module.min.js";
import { OrbitControls } from "/vendor/three-examples/controls/OrbitControls.js";
import { TransformControls } from "/vendor/three-examples/controls/TransformControls.js";

const $ = (id) => document.getElementById(id);
const canvas = $("map");
const ctx = canvas.getContext("2d");
const reducedMotion = matchMedia("(prefers-reduced-motion: reduce)").matches;
const pidHistory = [];
const held = new Set();
let state = null;
let route = null;
let selectedId = null;
let selectedNodeId = null;
let pointer = null;
let configRevision = null;
let telemetryReceivedAt = 0;
let stationReceivedAt = 0;
let lastUpdate = performance.now();
let frames = 0;
let webgl = null;
let cameraInitialized = false;
let renderingPaused = false;
let transformMode = "translate";
let roomSignature = "";
let currentView = "3d";
let nodeOptionSignature = "";
let autoRouteSignature = "";
let autoRouteTimer = null;
let autoRouteRevision = 0;
let missionStarting = false;
let editorSelectionSignature = "";
const dirtyEditorFields = new Set();
const dirtyTrolleyFields = new Set();
let trolleySignature = "";
const visualSimulation = {
    position: null,
    heading: 0,
    waypoints: [],
    waypointIndex: 0,
    running: false,
    lastFrameAt: 0,
    startRequest: Promise.resolve(),
};
const labelWorldPosition = new THREE.Vector3();

const numeric = (id) => Number($(id).value);
const finite = (value) => Number.isFinite(Number(value));

function toast(title, message = "", tone = "info") {
    const item = document.createElement("div");
    item.className = `toast ${tone}`;
    item.innerHTML = `<div><strong>${escapeHtml(title)}</strong><small>${escapeHtml(message)}</small></div>`;
    $("toasts").append(item);
    setTimeout(() => item.remove(), 4400);
}

function escapeHtml(value) {
    return String(value ?? "").replace(
        /[&<>'"]/g,
        (character) =>
            ({
                "&": "&amp;",
                "<": "&lt;",
                ">": "&gt;",
                "'": "&#39;",
                '"': "&quot;",
            })[character],
    );
}

async function request(url, options = {}) {
    const response = await fetch(url, {
        headers: { "Content-Type": "application/json" },
        ...options,
    });
    if (!response.ok) {
        const text = await response.text();
        let detail = text;
        try { detail = JSON.parse(text).detail ?? text; } catch (_) { /* plain-text response */ }
        throw new Error(detail || `${response.status} ${response.statusText}`);
    }
    return response.headers.get("content-type")?.includes("application/json")
        ? response.json()
        : null;
}

function obstacleList() {
    return state?.scene?.scene?.obstacles ?? [];
}
function selected() {
    return obstacleList().find((obstacle) => obstacle.id === selectedId);
}
function nodeList() {
    return state?.graph?.nodes ?? [];
}
function selectedNode() {
    return nodeList().find(
        (node) => Number(node.id) === Number(selectedNodeId),
    );
}
function currentPose() {
    const telemetry = state?.telemetry ?? {};
    if (state?.mode === "simulation" && telemetry.source === "simulation_encoder") return telemetry.pose;
    if (state?.mode === "simulation" && visualSimulation.position) {
        return {
            x_m: visualSimulation.position.x,
            y_m: visualSimulation.position.y,
            heading_rad: visualSimulation.heading,
            valid: true,
            simulated: true,
        };
    }
    if (state?.mode === "hardware" &&
        (!state.connection?.connected || Number(state.connection.last_rx_age_ms) > 1500)) return null;
    const candidates = [
        telemetry.odometry_pose?.valid === false ? null : telemetry.odometry_pose,
        telemetry.navigation_pose,
        telemetry.position_valid === false ? null : telemetry.pose,
        telemetry.odometry?.valid === false ? null : telemetry.odometry,
        telemetry.position?.valid === false ? null : telemetry.position,
    ];
    return candidates.find(
        (pose) => pose && finite(pose.x_m ?? pose.x) && finite(pose.y_m ?? pose.y),
    );
}

function disposeObject(object) {
    object.traverse((child) => {
        child.geometry?.dispose();
        const materials = child.material
            ? Array.isArray(child.material)
                ? child.material
                : [child.material]
            : [];
        materials.forEach((material) => {
            material.map?.dispose();
            material.dispose();
        });
    });
}

function clearGroup(group) {
    while (group.children.length) {
        const object = group.children.pop();
        disposeObject(object);
    }
}

function makeSegment(a, b, radius, color, y = 0.045) {
    const start = new THREE.Vector3(a[0], y, a[1]);
    const end = new THREE.Vector3(b[0], y, b[1]);
    const delta = end.clone().sub(start);
    const mesh = new THREE.Mesh(
        new THREE.CylinderGeometry(radius, radius, delta.length(), 10),
        new THREE.MeshStandardMaterial({
            color,
            roughness: 0.7,
            metalness: 0.05,
        }),
    );
    mesh.position.copy(start).add(end).multiplyScalar(0.5);
    mesh.quaternion.setFromUnitVectors(
        new THREE.Vector3(0, 1, 0),
        delta.normalize(),
    );
    return mesh;
}

function makeRack(obstacle) {
    const group = new THREE.Group();
    const width = Number(obstacle.sx);
    const depth = Number(obstacle.sy);
    const height = Math.max(0.8, Number(obstacle.sz ?? obstacle.z ?? 1.5));
    const selectedRack = obstacle.id === selectedId;
    const frameMaterial = new THREE.MeshStandardMaterial({
        color: selectedRack ? 0x16c784 : 0x4a4a52,
        roughness: 0.58,
        metalness: 0.12,
    });
    const shelfMaterial = new THREE.MeshStandardMaterial({
        color: selectedRack ? 0x0b8f62 : 0x6f5340,
        roughness: 0.76,
    });
    [0.12, height * 0.48, height - 0.12].forEach((level) => {
        const shelf = new THREE.Mesh(
            new THREE.BoxGeometry(width, 0.08, depth),
            shelfMaterial,
        );
        shelf.position.y = level - height / 2;
        group.add(shelf);
    });
    [-1, 1].forEach((xSide) =>
        [-1, 1].forEach((zSide) => {
            const post = new THREE.Mesh(
                new THREE.BoxGeometry(0.055, height, 0.055),
                frameMaterial,
            );
            post.position.set(
                xSide * (width / 2 - 0.04),
                0,
                zSide * (depth / 2 - 0.04),
            );
            group.add(post);
        }),
    );
    const sign = new THREE.Mesh(
        new THREE.BoxGeometry(Math.min(width * 0.5, 1.35), 0.22, 0.05),
        frameMaterial,
    );
    sign.position.set(0, height / 2 + 0.15, 0);
    group.add(sign);
    group.position.set(Number(obstacle.x), height / 2, Number(obstacle.y));
  // Map rotation is counter-clockwise in +X/+Y. Three.js uses +X/+Z on the
  // floor, so the Y-axis rotation needs the opposite sign.
  group.rotation.y = -Number(obstacle.rot ?? 0);
    group.userData = {
        obstacleId: obstacle.id,
        base: { sx: width, sy: depth, sz: height },
    };
    group.traverse((child) => {
        child.userData.obstacleId = obstacle.id;
    });
    return group;
}

function makeNodeLabel(node, active) {
    const label = document.createElement("canvas");
    // Draw labels at a much higher backing resolution. The previous 34 px font
    // occupied too little of a 112 px canvas and became an 8-10 px glyph after
    // the sprite was projected, which looked blurred even on a HiDPI display.
    label.width = 960;
    label.height = 192;
    const context = label.getContext("2d");
    context.fillStyle = active ? "rgba(11,143,98,.98)" : "rgba(7,10,13,.97)";
    context.fillRect(4, 4, 952, 184);
    context.strokeStyle = active ? "#66e6b6" : "#7fb8ff";
    context.lineWidth = 6;
    context.strokeRect(4, 4, 952, 184);
    context.fillStyle = "#ffffff";
    context.font = "700 104px Arial, sans-serif";
    context.textBaseline = "middle";
    context.fillText(
        `${node.id}  ${$("show-coordinates")?.checked ? `(${Number(node.x_m).toFixed(2)}, ${Number(node.y_m).toFixed(2)}) m` : String(node.name).slice(0, 22)}`,
        30,
        99,
        900,
    );
    const texture = new THREE.CanvasTexture(label);
    texture.colorSpace = THREE.SRGBColorSpace;
    texture.anisotropy = webgl?.renderer.capabilities.getMaxAnisotropy() ?? 4;
    const sprite = new THREE.Sprite(
        new THREE.SpriteMaterial({
            map: texture,
            transparent: true,
            depthTest: false,
            depthWrite: false,
            fog: false,
            toneMapped: false,
        }),
    );
    sprite.scale.set(1.6, 0.24, 1);
    sprite.position.set(0, 0.28, 0);
    sprite.visible = $("show-node-labels")?.checked ?? true;
    sprite.userData.screenHeightPx = 20;
    sprite.userData.screenAspect = label.width / label.height;
    sprite.renderOrder = 20;
    return sprite;
}

function makeNode(node) {
    const active = Number(node.id) === Number(selectedNodeId);
    const group = new THREE.Group();
    const marker = new THREE.Mesh(
        new THREE.CylinderGeometry(
            active ? 0.105 : 0.075,
            active ? 0.105 : 0.075,
            0.06,
            16,
        ),
        new THREE.MeshBasicMaterial({ color: active ? 0x16c784 : 0x9eabb8 }),
    );
    group.add(marker, makeNodeLabel(node, active));
    group.position.set(Number(node.x_m), 0.065, Number(node.y_m));
    group.userData = { nodeId: Number(node.id) };
    group.traverse((child) => {
        child.userData.nodeId = Number(node.id);
    });
    return group;
}

function makeRulerLabel(text, scale = 1, plaque = false) {
    const label = document.createElement("canvas");
    label.width = plaque ? 1536 : 768;
    label.height = 192;
    const context = label.getContext("2d");
    if (plaque) {
        context.fillStyle = "rgba(7,8,10,.97)";
        context.fillRect(4, 4, label.width - 8, 184);
        context.strokeStyle = "rgba(220,225,232,.72)";
        context.lineWidth = 4;
        context.strokeRect(4, 4, label.width - 8, 184);
    }
    context.fillStyle = "#ffffff";
    context.font = plaque
        ? "700 92px Consolas, monospace"
        : "700 104px Consolas, monospace";
    context.textAlign = "center";
    context.textBaseline = "middle";
    context.fillText(text, label.width / 2, 99, label.width - 48);
    const texture = new THREE.CanvasTexture(label);
    texture.colorSpace = THREE.SRGBColorSpace;
    texture.anisotropy = webgl?.renderer.capabilities.getMaxAnisotropy() ?? 4;
    const sprite = new THREE.Sprite(
        new THREE.SpriteMaterial({
            map: texture,
            transparent: true,
            depthTest: false,
            depthWrite: false,
            fog: false,
            toneMapped: false,
        }),
    );
    sprite.scale.set(
        (label.width / label.height) * 0.25 * scale,
        0.25 * scale,
        1,
    );
  sprite.userData.screenHeightPx = (plaque ? 24 : 18) * scale;
    sprite.userData.screenAspect = label.width / label.height;
    sprite.renderOrder = 18;
    return sprite;
}

function addLine(group, points, color = 0xa4a7ad, opacity = 0.82) {
    const geometry = new THREE.BufferGeometry().setFromPoints(
        points.map(([x, y, z]) => new THREE.Vector3(x, y, z)),
    );
    group.add(
        new THREE.LineSegments(
            geometry,
            new THREE.LineBasicMaterial({
                color,
                transparent: true,
                opacity,
                depthWrite: false,
            }),
        ),
    );
}

function makeFloorGrid(width, depth) {
    const group = new THREE.Group();
    const major = [];
    const minor = [];
    for (let index = 0; index <= Math.floor(width * 2 + 1e-6); index += 1) {
        const x = index / 2;
        const target = index % 2 === 0 ? major : minor;
        target.push([x, 0.008, 0], [x, 0.008, depth]);
    }
    for (let index = 0; index <= Math.floor(depth * 2 + 1e-6); index += 1) {
        const z = index / 2;
        const target = index % 2 === 0 ? major : minor;
        target.push([0, 0.008, z], [width, 0.008, z]);
    }
    // Exact far boundaries are still drawn when a room dimension is not a
    // multiple of 0.5 m. This mirrors the positioning server's floor plan.
    major.push(
        [width, 0.008, 0],
        [width, 0.008, depth],
        [0, 0.008, depth],
        [width, 0.008, depth],
    );
    addLine(group, minor, 0xffffff, 0.1);
    addLine(group, major, 0xffffff, 0.28);
    return group;
}

function makeFloorLabel(text, position, rotation = 0, size = 0.19) {
    const label = document.createElement("canvas");
    const scale = 3;
    const context = label.getContext("2d");
    context.font = '700 40px "JetBrains Mono", Consolas, monospace';
    const padding = 10;
    const logicalWidth =
        Math.ceil(context.measureText(text).width) + padding * 2;
    const logicalHeight = 48;
    label.width = logicalWidth * scale;
    label.height = logicalHeight * scale;
    const draw = label.getContext("2d");
    draw.scale(scale, scale);
    draw.font = '700 40px "JetBrains Mono", Consolas, monospace';
    draw.textBaseline = "middle";
    draw.fillStyle = "#ffffff";
    draw.fillText(text, padding, logicalHeight / 2);
    const texture = new THREE.CanvasTexture(label);
    texture.colorSpace = THREE.SRGBColorSpace;
    texture.anisotropy = webgl?.renderer.capabilities.getMaxAnisotropy() ?? 4;
    const mesh = new THREE.Mesh(
        new THREE.PlaneGeometry(
            (logicalWidth / 64) * size,
            (logicalHeight / 64) * size,
        ),
        new THREE.MeshBasicMaterial({
            map: texture,
            transparent: true,
            depthWrite: false,
            side: THREE.DoubleSide,
            fog: false,
            toneMapped: false,
        }),
    );
    mesh.rotation.x = -Math.PI / 2;
    mesh.rotation.z = rotation;
    mesh.position.copy(position);
    mesh.renderOrder = 18;
    return mesh;
}

function makeEdgeRuler(from, to, roomCentre, labelRotation = 0) {
    const group = new THREE.Group();
    const length = from.distanceTo(to);
    const direction = new THREE.Vector3().subVectors(to, from).normalize();
    const outward = new THREE.Vector3(-direction.z, 0, direction.x);
    const midpoint = from.clone().addScaledVector(direction, length / 2);
    if (outward.dot(roomCentre.clone().sub(midpoint)) > 0) outward.negate();
    const rulerFrom = from.clone().addScaledVector(outward, 0.3);
    const rulerTo = to.clone().addScaledVector(outward, 0.3);
    addLine(
        group,
        [
            [rulerFrom.x, 0.02, rulerFrom.z],
            [rulerTo.x, 0.02, rulerTo.z],
        ],
        0xffffff,
        0.9,
    );

    const tickCount = Math.floor(length * 2 + 1e-6);
    for (let index = 0; index <= tickCount; index += 1) {
        const value = index / 2;
        const point = rulerFrom.clone().addScaledVector(direction, value);
        const major = index % 2 === 0;
        const tickLength = major ? 0.22 : 0.11;
        const tickStart = point.clone().addScaledVector(outward, 0.02);
        const tickEnd = point.clone().addScaledVector(outward, tickLength);
        addLine(
            group,
            [
                [tickStart.x, 0.02, tickStart.z],
                [tickEnd.x, 0.02, tickEnd.z],
            ],
            0xffffff,
            major ? 1 : 0.75,
        );
        if (major && index > 0) {
            const labelPosition = point
                .clone()
                .addScaledVector(outward, tickLength + 0.16);
            labelPosition.y = 0.012;
            group.add(
                makeFloorLabel(`${value} m`, labelPosition, labelRotation),
            );
        }
    }
    if (length - tickCount / 2 > 0.01) {
        const tickEnd = rulerTo.clone().addScaledVector(outward, 0.22);
        addLine(
            group,
            [
                [rulerTo.x, 0.02, rulerTo.z],
                [tickEnd.x, 0.02, tickEnd.z],
            ],
            0xffffff,
            1,
        );
        const labelPosition = rulerTo.clone().addScaledVector(outward, 0.55);
        labelPosition.y = 0.012;
        group.add(
            makeFloorLabel(
                `${length.toFixed(2)} m`,
                labelPosition,
                labelRotation,
                0.17,
            ),
        );
    }
    return group;
}

function makeAxisArrow(direction, color) {
    const group = new THREE.Group();
    const length = 0.45;
    addLine(
        group,
        [
            [0, 0.025, 0],
            [direction.x * length, 0.025, direction.z * length],
        ],
        color,
        0.95,
    );
    const head = new THREE.Mesh(
        new THREE.ConeGeometry(0.035, 0.11, 12),
        new THREE.MeshBasicMaterial({ color }),
    );
    head.position.copy(direction).multiplyScalar(length);
    head.position.y = 0.025;
    head.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction);
    group.add(head);
    return group;
}

function makeRoomRulers(width, depth, height) {
    const group = new THREE.Group();
    const centre = new THREE.Vector3(width / 2, 0, depth / 2);
    group.add(
        makeEdgeRuler(
            new THREE.Vector3(0, 0.02, 0),
            new THREE.Vector3(width, 0.02, 0),
            centre,
            0,
        ),
    );
    group.add(
        makeEdgeRuler(
            new THREE.Vector3(0, 0.02, depth),
            new THREE.Vector3(width, 0.02, depth),
            centre,
            0,
        ),
    );
    group.add(
        makeEdgeRuler(
            new THREE.Vector3(0, 0.02, 0),
            new THREE.Vector3(0, 0.02, depth),
            centre,
            -Math.PI / 2,
        ),
    );
    group.add(
        makeEdgeRuler(
            new THREE.Vector3(width, 0.02, 0),
            new THREE.Vector3(width, 0.02, depth),
            centre,
            -Math.PI / 2,
        ),
    );

    const xAxis = makeAxisArrow(new THREE.Vector3(1, 0, 0), 0xff6b6b);
    const yAxis = makeAxisArrow(new THREE.Vector3(0, 0, 1), 0x6bff9c);
    group.add(xAxis, yAxis);
    const originDot = new THREE.Mesh(
        new THREE.SphereGeometry(0.04, 14, 12),
        new THREE.MeshBasicMaterial({ color: 0xd8e0ff }),
    );
    originDot.position.set(0, 0.025, 0);
    group.add(originDot);
    const origin = makeRulerLabel("0,0", 0.82);
    origin.position.set(-0.14, 0.16, -0.34);
    group.add(origin);
    const xLabel = makeRulerLabel("X →", 0.68);
    xLabel.position.set(0.61, 0.16, 0.1);
    group.add(xLabel);
    const yLabel = makeRulerLabel("Y →", 0.68);
    yLabel.position.set(0.1, 0.16, 0.61);
    group.add(yLabel);

    const widthLabel = makeRulerLabel(
        `width X ${width.toFixed(2)} m · grid 1 m`,
        1,
        true,
    );
    widthLabel.position.set(width / 2, 0.2, -1.05);
    group.add(widthLabel);
    const depthLabel = makeRulerLabel(`depth Y ${depth.toFixed(2)} m`, 1, true);
    depthLabel.position.set(-1.05, 0.2, depth / 2);
    group.add(depthLabel);
    const heightLabel = makeRulerLabel(
        `height ${height.toFixed(2)} m`,
        0.9,
        true,
    );
    heightLabel.position.set(width + 0.25, height, -0.25);
    group.add(heightLabel);
    group.userData.decorative = true;
    return group;
}

function trolleyDimensions() {
    const configured = state?.scene?.scene?.trolley ?? {};
    return {
        length_m: Number(configured.length_m ?? 0.465),
        width_m: Number(configured.width_m ?? 0.26),
        height_m: Number(configured.height_m ?? 0.51),
    };
}

function entryNode() {
    return (
        nodeList().find((node) => node.type === "entry") ??
        nodeList().find((node) => String(node.name ?? "").toLowerCase() === "masuk") ??
        nodeList()[0]
    );
}

function trolleyStartConfiguration() {
    const trolley = state?.scene?.scene?.trolley ?? {};
    return {
        mode: trolley.start_mode === "custom" ? "custom" : "node",
        x: Number(trolley.start_x_m),
        y: Number(trolley.start_y_m),
    };
}

function selectedStartNode() {
    const selectedId = Number($("route-start")?.value);
    return nodeList().find((node) => Number(node.id) === selectedId) ?? entryNode();
}

function simulationStartPosition() {
    const pose=state?.telemetry?.source==="simulation_encoder" ? state.telemetry.pose : null;
    if(pose) return {x:Number(pose.x_m),y:Number(pose.y_m),source:"current"};
    const node = selectedStartNode();
    return {
        x: Number(node?.x_m ?? state.map.width_m * 0.1),
        y: Number(node?.y_m ?? state.map.height_m * 0.1),
        source: "node",
    };
}

function resetVisualSimulationToStart() {
    if (!state || state.mode !== "simulation") return;
    const node = selectedStartNode();
    visualSimulation.position = new THREE.Vector2(Number(node.x_m),Number(node.y_m));
    visualSimulation.heading = numeric("pose-heading");
    visualSimulation.waypoints = [];
    visualSimulation.waypointIndex = 0;
    visualSimulation.running = false;
    visualSimulation.lastFrameAt = 0;
    if (webgl?.robot) webgl.robot.userData.lastPose = null;
}

function ensureVisualSimulationStart() {
    if (state?.mode === "simulation" && !visualSimulation.position) {
        resetVisualSimulationToStart();
    }
}

function addBeam(group, from, to, thickness, material) {
    const midpoint = from.clone().add(to).multiplyScalar(0.5);
    const direction = to.clone().sub(from);
    const beam = new THREE.Mesh(
        new THREE.BoxGeometry(thickness, direction.length(), thickness),
        material,
    );
    beam.position.copy(midpoint);
    beam.quaternion.setFromUnitVectors(
        new THREE.Vector3(0, 1, 0),
        direction.normalize(),
    );
    group.add(beam);
    return beam;
}

function createRobot(dimensions = trolleyDimensions()) {
    const robot = new THREE.Group();
    robot.name = "smart-trolley-3d";
    const length = dimensions.length_m;
    const width = dimensions.width_m;
    const height = dimensions.height_m;
    const wheelRadius = Math.min(length * 0.12, width * 0.21, height * 0.115);
    const wheelWidth = Math.max(0.018, Math.min(width * 0.12, 0.04));
    const basketLength = length * 0.72;
    const basketWidth = width * 0.82;
    const basketBottom = height * 0.37;
    const basketTop = height * 0.72;
    const basketHeight = basketTop - basketBottom;
    const materials = {
        teal: new THREE.MeshStandardMaterial({ color: 0x08a47b, roughness: 0.48, metalness: 0.08 }),
        tealDark: new THREE.MeshStandardMaterial({ color: 0x057359, roughness: 0.58, metalness: 0.06 }),
        white: new THREE.MeshStandardMaterial({ color: 0xf1eee7, roughness: 0.62, metalness: 0.03 }),
        gold: new THREE.MeshStandardMaterial({ color: 0xd49a28, roughness: 0.55, metalness: 0.2 }),
        tire: new THREE.MeshStandardMaterial({ color: 0x12352f, roughness: 0.82, metalness: 0.02 }),
        glow: new THREE.MeshStandardMaterial({ color: 0x42ed8c, emissive: 0x0b6e3a, emissiveIntensity: 0.7, roughness: 0.45 }),
    };
    const addBox = (sx, sy, sz, x, y, z, material) => {
        const mesh = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), material);
        mesh.position.set(x, y, z);
        robot.add(mesh);
        return mesh;
    };

    // Gold lower chassis and the green controller/battery enclosure.
    addBox(length * 0.72, height * 0.055, width * 0.64, 0, wheelRadius * 1.55, 0, materials.gold);
    addBox(length * 0.28, height * 0.09, width * 0.48, 0.02, wheelRadius * 1.9, 0, materials.glow);

    // Four wheels. Each pivot is retained so telemetry movement can roll them.
    const wheelPivots = [];
    [-1, 1].forEach((xSide) => [-1, 1].forEach((zSide) => {
        const pivot = new THREE.Group();
        pivot.position.set(
            xSide * length * 0.36,
            wheelRadius,
            zSide * (width / 2 - wheelWidth / 2),
        );
        const tire = new THREE.Mesh(
            new THREE.CylinderGeometry(wheelRadius, wheelRadius, wheelWidth, 20),
            materials.tire,
        );
        tire.rotation.x = Math.PI / 2;
        const rim = new THREE.Mesh(
            new THREE.CylinderGeometry(wheelRadius * 0.68, wheelRadius * 0.68, wheelWidth * 1.08, 18),
            materials.teal,
        );
        rim.rotation.x = Math.PI / 2;
        const hub = new THREE.Mesh(
            new THREE.CylinderGeometry(wheelRadius * 0.2, wheelRadius * 0.2, wheelWidth * 1.18, 14),
            materials.gold,
        );
        hub.rotation.x = Math.PI / 2;
        pivot.add(tire, rim, hub);
        robot.add(pivot);
        wheelPivots.push(pivot);
    }));

    // White legs connect the lower frame to the shopping basket.
    const legInsetX = length * 0.29;
    const legInsetZ = width * 0.35;
    [-1, 1].forEach((xSide) => [-1, 1].forEach((zSide) => {
        addBeam(
            robot,
            new THREE.Vector3(xSide * length * 0.33, wheelRadius * 1.65, zSide * legInsetZ),
            new THREE.Vector3(xSide * legInsetX, basketBottom, zSide * legInsetZ),
            Math.max(0.018, width * 0.075),
            materials.white,
        );
    }));

    // Open green basket: bottom, upper rails, and vertical ventilation slats.
    addBox(basketLength, height * 0.035, basketWidth, 0, basketBottom, 0, materials.tealDark);
    [-1, 1].forEach((zSide) => {
        addBox(basketLength, height * 0.045, width * 0.055, 0, basketTop, zSide * basketWidth / 2, materials.teal);
        for (let index = -3; index <= 3; index += 1) {
            addBox(
                length * 0.025,
                basketHeight,
                width * 0.038,
                index * basketLength / 8,
                basketBottom + basketHeight / 2,
                zSide * basketWidth / 2,
                materials.teal,
            );
        }
    });
    [-1, 1].forEach((xSide) => {
        addBox(length * 0.045, height * 0.045, basketWidth, xSide * basketLength / 2, basketTop, 0, materials.teal);
        addBox(length * 0.05, basketHeight * 0.82, basketWidth * 0.94, xSide * basketLength / 2, basketBottom + basketHeight / 2, 0, materials.white);
        for (let index = -2; index <= 2; index += 1) {
            addBox(
                length * 0.056,
                basketHeight * 0.54,
                width * 0.03,
                xSide * (basketLength / 2 + length * 0.026),
                basketBottom + basketHeight * 0.52,
                index * basketWidth / 7,
                materials.tealDark,
            );
        }
    });

    // Rear handle assembly styled after the supplied trolley reference.
    const handleX = -length * 0.3;
    [-1, 1].forEach((zSide) => {
        addBeam(
            robot,
            new THREE.Vector3(handleX, basketTop - height * 0.03, zSide * basketWidth * 0.42),
            new THREE.Vector3(-length * 0.4, height * 0.93, zSide * basketWidth * 0.42),
            Math.max(0.022, width * 0.085),
            materials.white,
        );
    });
    addBox(
        length * 0.11,
        width * 0.075,
        basketWidth * 1.08,
        -length * 0.4,
        height * 0.93,
        0,
        materials.teal,
    );

    robot.traverse((object) => {
        if (!object.isMesh) return;
        object.castShadow = true;
        object.receiveShadow = true;
    });
    robot.userData.wheels = wheelPivots;
    robot.userData.wheelRadius = wheelRadius;
    robot.userData.materials = Object.values(materials).map((material) => ({
        material,
        opacity: material.opacity,
    }));
    robot.userData.lastPose = null;
    robot.userData.preview = null;
    return robot;
}

function initWebgl() {
    const viewport = $("map3d");
    try {
        const renderer = new THREE.WebGLRenderer({
            antialias: true,
            alpha: false,
            powerPreference: "high-performance",
        });
        renderer.setPixelRatio(
            Math.min(devicePixelRatio || 1, innerWidth < 760 ? 1 : 2),
        );
        renderer.outputColorSpace = THREE.SRGBColorSpace;
        renderer.shadowMap.enabled = true;
        renderer.shadowMap.type = THREE.PCFSoftShadowMap;
        renderer.setClearColor(0x0b0e1a);
        renderer.domElement.setAttribute("aria-hidden", "true");
        viewport.prepend(renderer.domElement);

        const scene = new THREE.Scene();
        scene.background = new THREE.Color(0x0b0e1a);
        scene.fog = new THREE.Fog(0x0b0e1a, 30, 120);
        const camera = new THREE.PerspectiveCamera(50, 1, 0.05, 400);
        const controls = new OrbitControls(camera, renderer.domElement);
        controls.enableDamping = !reducedMotion;
        controls.dampingFactor = 0.075;
        controls.minDistance = 0.8;
        controls.maxDistance = 60;
        controls.maxPolarAngle = Math.PI * 0.495;
        controls.screenSpacePanning = false;

        scene.add(new THREE.HemisphereLight(0xdfe8ff, 0x1a2033, 0.85));
        const sun = new THREE.DirectionalLight(0xffffff, 1.5);
        sun.position.set(6, 12, 7);
        sun.castShadow = true;
        sun.shadow.mapSize.set(2048, 2048);
        scene.add(sun);
        const staticWorld = new THREE.Group();
        const graphWorld = new THREE.Group();
        const routeWorld = new THREE.Group();
        const poseWorld = new THREE.Group();
        scene.add(poseWorld);
        const robot = createRobot();
        const transform = new TransformControls(camera, renderer.domElement);
        transform.setSize(0.72);
        transform.setTranslationSnap(0.05);
        transform.setRotationSnap(Math.PI / 36);
        transform.setScaleSnap(0.05);
        scene.add(
            staticWorld,
            graphWorld,
            routeWorld,
            robot,
            transform.getHelper(),
        );
        transform.addEventListener("dragging-changed", (event) => {
            controls.enabled = !event.value;
        });
        transform.addEventListener("objectChange", syncSelectionFromTransform);
        transform.addEventListener("mouseUp", commitSelectionTransform);

        webgl = {
            viewport,
            renderer,
            scene,
            camera,
            controls,
            transform,
            staticWorld,
            graphWorld,
            routeWorld,
            poseWorld,
            robot,
            sun,
            rackObjects: new Map(),
            nodeObjects: new Map(),
            raycaster: new THREE.Raycaster(),
            pointer: new THREE.Vector2(),
            staticSignature: "",
            graphSignature: "",
            routeSignature: "",
            firstFrame: true,
        };
        renderer.domElement.addEventListener("click", selectObjectFrom3d);
        resetCamera();

        const observer = new ResizeObserver(() => resize3d());
        observer.observe(viewport);
        renderer.domElement.addEventListener("webglcontextlost", (event) => {
            event.preventDefault();
            showWebglFallback(
                "Konteks WebGL terhenti. Gunakan Map editor atau muat ulang halaman.",
            );
        });
        animate3d();
    } catch (error) {
        showWebglFallback(error.message);
    }
}

function showWebglFallback(message) {
    $("scene-loading").classList.add("done");
    $("webgl-fallback").classList.remove("hidden");
    const paragraph = $("webgl-fallback").querySelector("p");
    if (message)
        paragraph.textContent = `WebGL tidak dapat dimulai: ${message}. Seluruh kontrol misi tetap tersedia.`;
}

function resize3d() {
    if (!webgl) return;
    const width = webgl.viewport.clientWidth;
    const height = webgl.viewport.clientHeight;
    if (!width || !height) return;
    webgl.renderer.setSize(width, height, false);
    webgl.camera.aspect = width / height;
    webgl.camera.updateProjectionMatrix();
}

function resetCamera() {
    if (!webgl) return;
    const width = state?.map?.width_m ?? 12;
    const depth = state?.map?.height_m ?? 8;
    const height = Number(state?.scene?.scene?.room?.height ?? 2.7);
    const radius = Math.hypot(width, depth, height) / 2;
    const viewportWidth = Math.max(webgl.viewport.clientWidth, 1);
    const viewportHeight = Math.max(webgl.viewport.clientHeight, 1);
    const aspect = viewportWidth / viewportHeight;
    const verticalFov = THREE.MathUtils.degToRad(webgl.camera.fov);
    const horizontalFov = 2 * Math.atan(Math.tan(verticalFov / 2) * aspect);
    const distance =
        (radius / Math.sin(Math.min(verticalFov, horizontalFov) / 2)) * 0.90;
    const centre = new THREE.Vector3(width / 2, height / 2, depth / 2);
    const direction = new THREE.Vector3(0, 1, 0.08).normalize();
    webgl.camera.position.copy(centre).addScaledVector(direction, distance);
    webgl.controls.target.copy(centre);
    const span = Math.max(width, depth, 1);
    webgl.scene.fog.near = Math.max(span * 0.9, distance * 0.9);
    webgl.scene.fog.far = Math.max(
        webgl.scene.fog.near + span * 2.5,
        distance * 3.2,
    );
    webgl.controls.minDistance = Math.max(0.8, span * 0.12);
    webgl.controls.maxDistance = Math.max(60, span * 5);
    webgl.controls.update();
    setCameraButton("perspective");
}

function topCamera() {
    if (!webgl) return;
    const width = state?.map?.width_m ?? 12;
    const depth = state?.map?.height_m ?? 8;
    const height = Number(state?.scene?.scene?.room?.height ?? 2.7);
    const radius = Math.hypot(width, depth, height) / 2;
    const viewportWidth = Math.max(webgl.viewport.clientWidth, 1);
    const viewportHeight = Math.max(webgl.viewport.clientHeight, 1);
    const verticalFov = THREE.MathUtils.degToRad(webgl.camera.fov);
    const horizontalFov =
        2 *
        Math.atan(Math.tan(verticalFov / 2) * (viewportWidth / viewportHeight));
    const distance =
        (radius / Math.sin(Math.min(verticalFov, horizontalFov) / 2)) * 1.12;
    webgl.camera.position.set(width / 2, distance, depth / 2 + 0.001);
    webgl.controls.target.set(width / 2, 0, depth / 2);
    webgl.controls.update();
    setCameraButton("top");
}

function zoomCamera(factor) {
    if (!webgl) return;
    const offset = webgl.camera.position
        .clone()
        .sub(webgl.controls.target)
        .multiplyScalar(factor);
    const distance = Math.max(
        webgl.controls.minDistance,
        Math.min(webgl.controls.maxDistance, offset.length()),
    );
    webgl.camera.position
        .copy(webgl.controls.target)
        .add(offset.setLength(distance));
    webgl.controls.update();
}

function focusTrolleyCamera() {
    if (!webgl?.robot || !state) return;
    const dimensions = trolleyDimensions();
    const target = webgl.robot.position.clone();
    target.y = dimensions.height_m * 0.45;
    const distance = Math.max(
        0.85,
        dimensions.length_m * 3.2,
        dimensions.height_m * 2.8,
    );
    const direction = new THREE.Vector3(1.2, 0.8, 1.35).normalize();
    webgl.camera.position.copy(target).addScaledVector(direction, distance);
    webgl.controls.target.copy(target);
    webgl.controls.update();
    setCameraButton("perspective");
}

function setCameraButton(kind) {
    $("camera-perspective").classList.toggle("on", kind === "perspective");
    $("camera-top").classList.toggle("on", kind === "top");
    $("camera-perspective").setAttribute(
        "aria-pressed",
        String(kind === "perspective"),
    );
    $("camera-top").setAttribute("aria-pressed", String(kind === "top"));
}

function setTransformMode(mode) {
    if (state?.mission_active || visualSimulation.running || missionStarting) return;
    const nodeActive = Boolean(selectedNode());
    transformMode = nodeActive ? "translate" : mode;
    document.querySelectorAll("[data-transform]").forEach((button) => {
        const unavailable =
            nodeActive && button.dataset.transform !== "translate";
        button.disabled = unavailable;
        button.classList.toggle(
            "on",
            button.dataset.transform === transformMode,
        );
    });
    if (!webgl) return;
    webgl.transform.setMode(transformMode);
    webgl.transform.setSpace(transformMode === "translate" ? "world" : "local");
    webgl.transform.showX = true;
    // Nodes live on the floor plane, and racks derive their centre Z from their
    // height. Translation therefore only exposes the horizontal X/Z axes.
    webgl.transform.showY = !nodeActive && transformMode === "scale";
    webgl.transform.showZ = true;
    if (transformMode === "rotate") {
        webgl.transform.showX = false;
        webgl.transform.showY = true;
        webgl.transform.showZ = false;
    }
}

function attachSelectedObject() {
    if (!webgl) return;
    const object = selectedNode()
        ? webgl.nodeObjects.get(Number(selectedNodeId))
        : webgl.rackObjects.get(selectedId);
    if (!object) {
        webgl.transform.detach();
        $("transformbar").classList.add("hidden");
        return;
    }
    webgl.transform.attach(object);
    setTransformMode(transformMode);
    $("transform-selection").textContent = selectedNode()
        ? `NODE ${selectedNode().id} · ${selectedNode().name}`
        : (selected()?.label ?? selectedId);
    $("transformbar").classList.remove("hidden");
}

function selectObjectFrom3d(event) {
    if (!webgl || !state || state.mission_active || visualSimulation.running || missionStarting || webgl.transform.dragging || webgl.transform.axis)
        return;
    const rect = webgl.renderer.domElement.getBoundingClientRect();
    webgl.pointer.set(
        ((event.clientX - rect.left) / rect.width) * 2 - 1,
        -((event.clientY - rect.top) / rect.height) * 2 + 1,
    );
    webgl.raycaster.setFromCamera(webgl.pointer, webgl.camera);
    const selectable = [
        ...webgl.rackObjects.values(),
        ...webgl.nodeObjects.values(),
    ];
    const hit = webgl.raycaster
        .intersectObjects(selectable, true)
        .find(
            (item) =>
                item.object.userData.obstacleId || item.object.userData.nodeId,
        );
    selectedId = hit?.object.userData.obstacleId ?? null;
    selectedNodeId = hit?.object.userData.nodeId ?? null;
    openTab("map");
    refreshSelected();
    webgl.staticSignature = "";
    rebuildStatic3d();
}

function syncSelectionFromTransform() {
    if (state?.mission_active || visualSimulation.running || missionStarting) return;
    if (!webgl?.transform.object) return;
    const object = webgl.transform.object;
    if (object.userData.nodeId) {
        const node = nodeList().find(
            (item) => Number(item.id) === Number(object.userData.nodeId),
        );
        if (!node) return;
        object.position.y = 0.065;
        node.x_m = Math.max(0, Math.min(state.map.width_m, object.position.x));
        node.y_m = Math.max(0, Math.min(state.map.height_m, object.position.z));
        object.position.x = node.x_m;
        object.position.z = node.y_m;
        webgl.graphSignature = "";
        webgl.routeSignature = "";
        rebuildGraph3d();
        rebuildRoute3d();
        refreshSelected();
        drawEditor();
        return;
    }
    const obstacle = obstacleList().find(
        (item) => item.id === object.userData.obstacleId,
    );
    if (!obstacle) return;
    const base = object.userData.base;
    obstacle.x = object.position.x;
    obstacle.y = object.position.z;
    obstacle.rot = -object.rotation.y;
    obstacle.sx = Math.max(0.1, Math.abs(base.sx * object.scale.x));
    obstacle.sy = Math.max(0.1, Math.abs(base.sy * object.scale.z));
    obstacle.sz = Math.max(0.1, Math.abs(base.sz * object.scale.y));
    obstacle.z = obstacle.sz / 2;
    clampObstacleToMap(obstacle);
    object.position.x = obstacle.x;
    object.position.z = obstacle.y;
    object.position.y = obstacle.z;
    refreshSelected();
    drawEditor();
}

async function commitSelectionTransform() {
    syncSelectionFromTransform();
    try {
        if (selectedNode()) {
            await saveGraph();
            toast(
                "Node tersimpan",
                `${selectedNode()?.name ?? selectedNodeId} diperbarui dari scene 3D.`,
            );
        } else {
            await saveScene();
            toast(
                "Rack tersimpan",
                `${selected()?.label ?? selectedId} diperbarui dari scene 3D.`,
            );
        }
    } catch (error) {
        toast("Transform ditolak", error.message, "error");
        await load();
    }
}

function rebuildStatic3d() {
    if (!webgl || !state) return;
    const signature = JSON.stringify([
        state.map.width_m,
        state.map.height_m,
        state.scene.scene.obstacles,
        state.graph,
        selectedId,
        selectedNodeId,
        $("show-node-labels")?.checked,
        $("show-coordinates")?.checked,
    ]);
    if (signature === webgl.staticSignature) return;
    webgl.staticSignature = signature;
    webgl.transform.detach();
    webgl.rackObjects.clear();
    webgl.nodeObjects.clear();
    clearGroup(webgl.staticWorld);
    const world = webgl.staticWorld;
    const width = state.map.width_m;
    const depth = state.map.height_m;

    const floor = new THREE.Mesh(
        new THREE.BoxGeometry(width, 0.06, depth),
        new THREE.MeshStandardMaterial({
            color: 0x24242b,
            roughness: 0.95,
            metalness: 0.05,
        }),
    );
    floor.position.set(width / 2, -0.03, depth / 2);
    floor.receiveShadow = true;
    world.add(floor);

    world.add(makeFloorGrid(width, depth));

    world.add(
        makeRoomRulers(
            width,
            depth,
            Number(state.scene.scene.room.height ?? 2.7),
        ),
    );

    const zoneMaterial = new THREE.MeshBasicMaterial({
        color: 0x7d1723,
        transparent: true,
        opacity: 0.18,
        side: THREE.DoubleSide,
    });
    const zoneWidth = Math.min(1.25, width * 0.12);
    const zoneDepth = Math.min(0.75, depth * 0.12);
    [
        [width * 0.12, depth * 0.22, zoneWidth, zoneDepth],
        [width * 0.82, depth * 0.22, zoneWidth, zoneDepth],
    ].forEach(([x, z, sx, sz]) => {
        const zone = new THREE.Mesh(
            new THREE.PlaneGeometry(sx, sz),
            zoneMaterial.clone(),
        );
        zone.rotation.x = -Math.PI / 2;
        zone.position.set(x, 0.012, z);
        world.add(zone);
    });

    const roomHeight = Number(state.scene.scene.room.height ?? 2.7);
    const wallMaterial = new THREE.MeshStandardMaterial({
        color: 0x3a3a46,
        transparent: true,
        opacity: 0.15,
        side: THREE.DoubleSide,
        roughness: 1,
        depthWrite: false,
    });
    [
        [width, roomHeight, 0.06, width / 2, roomHeight / 2, 0],
        [width, roomHeight, 0.06, width / 2, roomHeight / 2, depth],
        [0.06, roomHeight, depth, 0, roomHeight / 2, depth / 2],
        [0.06, roomHeight, depth, width, roomHeight / 2, depth / 2],
    ].forEach(([sx, sy, sz, x, y, z]) => {
        const wall = new THREE.Mesh(
            new THREE.BoxGeometry(sx, sy, sz),
            wallMaterial,
        );
        wall.position.set(x, y, z);
        world.add(wall);
    });

    obstacleList().forEach((obstacle) => {
        const rack = makeRack(obstacle);
        rack.traverse((child) => {
            if (child.isMesh) child.castShadow = true;
        });
        webgl.rackObjects.set(obstacle.id, rack);
        world.add(rack);
    });
    state.graph.nodes.forEach((node) => {
        const marker = makeNode(node);
        webgl.nodeObjects.set(Number(node.id), marker);
        world.add(marker);
    });
    attachSelectedObject();
}

function rebuildGraph3d() {
    if (!webgl || !state) return;
    const signature = JSON.stringify([
        state.graph.edges,
        $("show-edge-distances")?.checked,
        state.graph.nodes.map((node) => [node.id, node.x_m, node.y_m]),
    ]);
    if (signature === webgl.graphSignature) return;
    webgl.graphSignature = signature;
    clearGroup(webgl.graphWorld);
    const byId = Object.fromEntries(
        state.graph.nodes.map((node) => [node.id, node]),
    );
    state.graph.edges.forEach((edge) => {
        const a = byId[edge.from];
        const b = byId[edge.to];
        if (a && b && edge.enabled !== false)
            webgl.graphWorld.add(
                makeSegment(
                    [a.x_m, a.y_m],
                    [b.x_m, b.y_m],
                    0.014,
                    0x474750,
                    0.025,
                ),
            );
        if (a && b && edge.enabled !== false && $("show-edge-distances")?.checked) {
            const label = makeRulerLabel(`${Math.hypot(b.x_m-a.x_m,b.y_m-a.y_m).toFixed(2)} m`,0.55);
            label.position.set((a.x_m+b.x_m)/2,0.16,(a.y_m+b.y_m)/2);
            webgl.graphWorld.add(label);
        }
    });
}

function rebuildRoute3d() {
    if (!webgl || !state) return;
    const byId = Object.fromEntries(
        state.graph.nodes.map((node) => [node.id, node]),
    );
    const signature = JSON.stringify([state.telemetry?.navigation?.segment_index, state.telemetry?.navigation?.state,
        route?.segments?.[0],
        (route?.nodes ?? []).map((nodeId) => [
            nodeId,
            byId[nodeId]?.x_m,
            byId[nodeId]?.y_m,
        ]),
    ]);
    if (signature === webgl.routeSignature) return;
    webgl.routeSignature = signature;
    clearGroup(webgl.routeWorld);
    if (!route?.nodes?.length) return;
    const entry=route.segments?.[0];
    if(entry?.from===-1) webgl.routeWorld.add(makeSegment(
        [entry.from_x_m,entry.from_y_m],[entry.to_x_m,entry.to_y_m],0.035,
        state.telemetry?.navigation?.segment_index>0?0x28ba85:0xf5b85d,0.075));
    route.nodes.slice(1).forEach((nodeId, index) => {
        const a = byId[route.nodes[index]];
        const b = byId[nodeId];
        if (a && b)
            webgl.routeWorld.add(
                makeSegment(
                    [a.x_m, a.y_m],
                    [b.x_m, b.y_m],
                    0.035,
                    state.telemetry?.navigation?.destination_node === route.nodes.at(-1) &&
                    (state.telemetry.navigation.state === "ARRIVED" || index+(entry?.from===-1?1:0) < state.telemetry.navigation.segment_index)
                        ? 0x28ba85 : 0xf5b85d,
                    0.075,
                ),
            );
    });
    route.nodes.forEach((nodeId) => {
        const node = byId[nodeId];
        if (!node) return;
        const dot = new THREE.Mesh(
            new THREE.SphereGeometry(0.075, 12, 8),
            new THREE.MeshBasicMaterial({ color: 0xffd99b }),
        );
        dot.position.set(node.x_m, 0.075, node.y_m);
        webgl.routeWorld.add(dot);
    });
}

function applyRobotPose(x, y, heading, preview = false) {
    if (!webgl?.robot) return;
    const previousPose = webgl.robot.userData.lastPose;
    if (!preview && previousPose) {
        const dx = x - previousPose.x;
        const dy = y - previousPose.y;
        const signedDistance = dx * Math.cos(heading) + dy * Math.sin(heading);
        if (Math.abs(signedDistance) < Math.max(state.map.width_m, state.map.height_m)) {
            const wheelRotation = signedDistance / webgl.robot.userData.wheelRadius;
            webgl.robot.userData.wheels.forEach((wheel) => {
                wheel.rotation.z -= wheelRotation;
            });
        }
    }
    webgl.robot.userData.lastPose = preview ? null : { x, y };
    if (webgl.robot.userData.preview !== preview) {
        webgl.robot.userData.preview = preview;
        webgl.robot.userData.materials.forEach(({ material, opacity }) => {
            material.transparent = preview;
            material.opacity = preview ? Math.min(opacity, 0.42) : opacity;
            material.depthWrite = !preview;
            material.needsUpdate = true;
        });
    }
    webgl.robot.visible = true;
    webgl.robot.position.set(x, 0, y);
    webgl.robot.rotation.y = -heading;
}

function syncRobot() {
    if (!webgl || !state) return;
    const pose = currentPose();
    const hasValidPose =
        pose && finite(pose.x_m ?? pose.x) && finite(pose.y_m ?? pose.y);
    if (hasValidPose) {
        applyRobotPose(
            Number(pose.x_m ?? pose.x),
            Number(pose.y_m ?? pose.y),
            Number(pose.heading_rad ?? pose.heading ?? 0),
            false,
        );
        return;
    }
    const parkingNode = selectedStartNode();
    applyRobotPose(
        Number(parkingNode?.x_m ?? state.map.width_m * 0.1),
        Number(parkingNode?.y_m ?? state.map.height_m * 0.1),
        0,
        true,
    );
}

function startVisualSimulation() {
    if (state?.mode !== "simulation" || !route?.nodes?.length) return;
    const byId = Object.fromEntries(nodeList().map((node) => [Number(node.id), node]));
    const start = simulationStartPosition();
    const points = [new THREE.Vector2(start.x, start.y)];
    route.nodes.forEach((nodeId) => {
        const node = byId[Number(nodeId)];
        if (!node) return;
        const point = new THREE.Vector2(Number(node.x_m), Number(node.y_m));
        if (!points.at(-1).equals(point)) points.push(point);
    });
    if (points.length < 2) {
        toast("Simulasi selesai", "Posisi awal sudah berada di tujuan.");
        return;
    }
    visualSimulation.position = points[0].clone();
    visualSimulation.waypoints = points;
    visualSimulation.waypointIndex = 1;
    visualSimulation.running = true;
    state.mission_active = true;
    visualSimulation.startRequest = saveSimulationSettings().then(() => request("/api/simulation/start", { method: "POST", body: JSON.stringify({
        start: Number($("route-start").value), destination: Number($("route-destination").value),
        heading_rad: numeric("pose-heading") }) })).catch((error) => {
        stopVisualSimulation(false);
        toast("Simulasi gagal", error.message, "error");
    });
    visualSimulation.lastFrameAt = performance.now();
    webgl.robot.userData.lastPose = null;
    setHardwareAvailability();
    toast(
        "Simulasi dimulai",
        `${route.nodes[0]} → ${$("route-destination").selectedOptions[0]?.textContent ?? "D"}`,
    );
}

function stopVisualSimulation(resetToStart = false) {
    visualSimulation.running = false;
    visualSimulation.lastFrameAt = 0;
    if (state?.mode === "simulation") {
        state.mission_active = false;
        const stopped = visualSimulation.startRequest.then(() => request("/api/simulation/stop", { method: "POST" })).catch((error) =>
            toast("Status simulasi gagal", error.message, "error"));
        visualSimulation.startRequest = Promise.resolve();
        if (resetToStart) resetVisualSimulationToStart();
        setHardwareAvailability();
        return stopped;
    }
    visualSimulation.lastFrameAt = 0;
    if (resetToStart) resetVisualSimulationToStart();
    setHardwareAvailability();
}

function updateVisualSimulation() {
    if (state?.mode !== "simulation" || state.telemetry?.source !== "simulation_encoder") return;
    const pose = state.telemetry.pose;
    if (pose && finite(pose.x_m) && finite(pose.y_m)) {
        visualSimulation.position = new THREE.Vector2(pose.x_m, pose.y_m);
        visualSimulation.heading = pose.heading_rad;
        applyRobotPose(pose.x_m, pose.y_m, pose.heading_rad, false);
    }
    if (["ARRIVED", "ERROR", "EMERGENCY_STOP"].includes(state.telemetry.navigation?.state)) {
        visualSimulation.running = false;
    }
}

function rebuildTrolley3d() {
    if (!webgl || !state) return;
    const dimensions = trolleyDimensions();
    const signature = JSON.stringify(dimensions);
    if (signature === trolleySignature) return;
    trolleySignature = signature;
    const previous = webgl.robot;
    const trolley = createRobot(dimensions);
    webgl.scene.add(trolley);
    webgl.robot = trolley;
    if (previous) {
        webgl.scene.remove(previous);
        disposeObject(previous);
    }
}

function updateScenePresentation() {
    if (!webgl || !state) return;
    const width = Number(state.map.width_m);
    const depth = Number(state.map.height_m);
    const span = Math.max(width, depth, 1);
    const distance = webgl.camera.position.distanceTo(webgl.controls.target);
    const near = Math.max(span * 0.9, distance * 0.9);
    webgl.scene.fog.near = near;
    webgl.scene.fog.far = Math.max(near + span * 2.5, distance * 3.2);

    const viewportHeight = Math.max(webgl.renderer.domElement.clientHeight, 1);
    webgl.camera.updateMatrixWorld();
    webgl.staticWorld.traverse((object) => {
        if (!object.isSprite || !object.userData.screenHeightPx) return;
        const viewPosition = object
            .getWorldPosition(labelWorldPosition)
            .applyMatrix4(webgl.camera.matrixWorldInverse);
        const worldPerPixel =
            (2 *
                Math.tan(THREE.MathUtils.degToRad(webgl.camera.fov) / 2) *
                Math.max(-viewPosition.z, 0.05)) /
            viewportHeight;
        const height = object.userData.screenHeightPx * worldPerPixel;
        object.scale.set(height * object.userData.screenAspect, height, 1);
    });
}

function animate3d() {
    if (!webgl) return;
    requestAnimationFrame(animate3d);
    if (!reducedMotion) webgl.controls.update();
    updateVisualSimulation(performance.now());
    updateScenePresentation();
    if (!renderingPaused) webgl.renderer.render(webgl.scene, webgl.camera);
    if (webgl.firstFrame) {
        webgl.firstFrame = false;
        requestAnimationFrame(() => $("scene-loading").classList.add("done"));
    }
}

function mToPx(x, y) {
    const pad = 54;
    const sx = (canvas.width - pad * 2) / state.map.width_m;
    const sy = (canvas.height - pad * 2) / state.map.height_m;
    return [pad + x * sx, canvas.height - pad - y * sy];
}

function pxToM(x, y) {
    const pad = 54;
    const sx = (canvas.width - pad * 2) / state.map.width_m;
    const sy = (canvas.height - pad * 2) / state.map.height_m;
    return [(x - pad) / sx, (canvas.height - pad - y) / sy];
}

function obstacleLocalToWorld(obstacle, localX, localY) {
    const angle = Number(obstacle.rot ?? 0);
    const cosine = Math.cos(angle);
    const sine = Math.sin(angle);
    return [
        Number(obstacle.x) + localX * cosine - localY * sine,
        Number(obstacle.y) + localX * sine + localY * cosine,
    ];
}

function obstacleWorldToLocal(obstacle, worldX, worldY) {
    const angle = Number(obstacle.rot ?? 0);
    const cosine = Math.cos(angle);
    const sine = Math.sin(angle);
    const dx = worldX - Number(obstacle.x);
    const dy = worldY - Number(obstacle.y);
    return [dx * cosine + dy * sine, -dx * sine + dy * cosine];
}

function obstacleMapExtents(obstacle) {
    const angle = Number(obstacle.rot ?? 0);
    const cosine = Math.abs(Math.cos(angle));
    const sine = Math.abs(Math.sin(angle));
    return [
        (Number(obstacle.sx) * cosine + Number(obstacle.sy) * sine) / 2,
        (Number(obstacle.sx) * sine + Number(obstacle.sy) * cosine) / 2,
    ];
}

function clampObstacleToMap(obstacle) {
    const [extentX, extentY] = obstacleMapExtents(obstacle);
    obstacle.x = Math.max(
        extentX,
        Math.min(Number(state.map.width_m) - extentX, Number(obstacle.x)),
    );
    obstacle.y = Math.max(
        extentY,
        Math.min(Number(state.map.height_m) - extentY, Number(obstacle.y)),
    );
}

function obstacleFitsMap(obstacle) {
    const [extentX, extentY] = obstacleMapExtents(obstacle);
    return (
        extentX * 2 <= Number(state.map.width_m) &&
        extentY * 2 <= Number(state.map.height_m) &&
        Number(obstacle.x) >= extentX &&
        Number(obstacle.x) <= Number(state.map.width_m) - extentX &&
        Number(obstacle.y) >= extentY &&
        Number(obstacle.y) <= Number(state.map.height_m) - extentY
    );
}

function drawEditor() {
    if (!state) return;
    const { width, height } = canvas;
    const pad = 54;
    ctx.clearRect(0, 0, width, height);
    ctx.fillStyle = "#111920";
    ctx.fillRect(0, 0, width, height);
    ctx.fillStyle = "#18242d";
    ctx.fillRect(pad, pad, width - pad * 2, height - pad * 2);
    ctx.strokeStyle = "#263944";
    ctx.lineWidth = 1;
    for (let x = 0; x <= state.map.width_m; x += 1) {
        const [px] = mToPx(x, 0);
        ctx.beginPath();
        ctx.moveTo(px, pad);
        ctx.lineTo(px, height - pad);
        ctx.stroke();
    }
    for (let y = 0; y <= state.map.height_m; y += 1) {
        const [, py] = mToPx(0, y);
        ctx.beginPath();
        ctx.moveTo(pad, py);
        ctx.lineTo(width - pad, py);
        ctx.stroke();
    }
    ctx.strokeStyle = "#526875";
    ctx.lineWidth = 2;
    ctx.strokeRect(pad, pad, width - pad * 2, height - pad * 2);
    ctx.fillStyle = "#8e9ba7";
    ctx.font = "12px Inter, sans-serif";
    ctx.fillText("smart_market_map · origin bottom-left · metres", pad, 30);

    const byId = Object.fromEntries(
        state.graph.nodes.map((node) => [node.id, node]),
    );
    ctx.strokeStyle = "#3e5b6a";
    ctx.lineWidth = 2;
    state.graph.edges.forEach((edge) => {
        const a = byId[edge.from];
        const b = byId[edge.to];
        const [ax, ay] = mToPx(a.x_m, a.y_m);
        const [bx, by] = mToPx(b.x_m, b.y_m);
        ctx.beginPath();
        ctx.moveTo(ax, ay);
        ctx.lineTo(bx, by);
        ctx.stroke();
    });
    if (route?.nodes?.length) {
        ctx.strokeStyle = "#f5b85d";
        ctx.lineWidth = 6;
        ctx.lineCap = "round";
        ctx.lineJoin = "round";
        ctx.beginPath();
        route.nodes.forEach((id, index) => {
            const [x, y] = mToPx(byId[id].x_m, byId[id].y_m);
            index ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
        });
        ctx.stroke();
    }
    obstacleList().forEach((obstacle) => {
        const halfWidth = Number(obstacle.sx) / 2;
        const halfDepth = Number(obstacle.sy) / 2;
        const corners = [
            [-halfWidth, -halfDepth],
            [halfWidth, -halfDepth],
            [halfWidth, halfDepth],
            [-halfWidth, halfDepth],
        ].map(([localX, localY]) =>
            mToPx(...obstacleLocalToWorld(obstacle, localX, localY)),
        );
        const active = obstacle.id === selectedId;
        ctx.fillStyle = active ? "#684f2f" : "#3b4b56";
        ctx.strokeStyle = active ? "#f5b85d" : "#7d929e";
        ctx.lineWidth = active ? 3 : 2;
        ctx.beginPath();
        corners.forEach(([x, y], index) =>
            index ? ctx.lineTo(x, y) : ctx.moveTo(x, y),
        );
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
        const [centreX, centreY] = mToPx(obstacle.x, obstacle.y);
        ctx.fillStyle = active ? "#ffe0aa" : "#d8e0e5";
        ctx.font = "600 12px Inter, sans-serif";
        ctx.textAlign = "center";
        ctx.fillText(obstacle.label ?? obstacle.id, centreX, centreY + 4);
        ctx.textAlign = "start";
        if (active) {
            const [resizeX, resizeY] = corners[1];
            ctx.fillStyle = "#f5b85d";
            ctx.fillRect(resizeX - 7, resizeY - 7, 14, 14);
            const rotationWorld = obstacleLocalToWorld(
                obstacle,
                0,
                halfDepth + 0.4,
            );
            const [rotationX, rotationY] = mToPx(...rotationWorld);
            const [topX, topY] = mToPx(
                ...obstacleLocalToWorld(obstacle, 0, halfDepth),
            );
            ctx.strokeStyle = "#65e0b1";
            ctx.lineWidth = 2;
            ctx.beginPath();
            ctx.moveTo(topX, topY);
            ctx.lineTo(rotationX, rotationY);
            ctx.stroke();
            ctx.fillStyle = "#0b8f62";
            ctx.beginPath();
            ctx.arc(rotationX, rotationY, 8, 0, Math.PI * 2);
            ctx.fill();
            ctx.strokeStyle = "#b9ffe4";
            ctx.stroke();
        }
    });
    state.graph.nodes.forEach((node) => {
        const [x, y] = mToPx(node.x_m, node.y_m);
        const active = Number(node.id) === Number(selectedNodeId);
        ctx.fillStyle = active ? "#0b8f62" : "#7fb8ff";
        ctx.beginPath();
        ctx.arc(x, y, active ? 9 : 6, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = active ? "#d8fff0" : "#dcecff";
        ctx.font = "11px SFMono-Regular, Consolas, monospace";
        ctx.fillText(`${node.id} · ${node.name}`, x + 10, y - 8);
    });
    const pose = currentPose();
    if (pose && finite(pose.x_m ?? pose.x) && finite(pose.y_m ?? pose.y)) {
        const [x, y] = mToPx(
            Number(pose.x_m ?? pose.x),
            Number(pose.y_m ?? pose.y),
        );
        ctx.fillStyle = "#6ad6a0";
        ctx.beginPath();
        ctx.arc(x, y, 9, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = "#e8fff4";
        ctx.lineWidth = 2;
        ctx.stroke();
    }
}

function pick(mx, my) {
    return obstacleList()
        .slice()
        .reverse()
        .find((obstacle) => {
            const [localX, localY] = obstacleWorldToLocal(obstacle, mx, my);
            return (
                Math.abs(localX) <= Number(obstacle.sx) / 2 &&
                Math.abs(localY) <= Number(obstacle.sy) / 2
            );
        });
}

function pickNode(mx, my) {
    const tolerance = Math.max(state.map.width_m, state.map.height_m) * 0.022;
    return nodeList()
        .slice()
        .reverse()
        .find((node) => Math.hypot(node.x_m - mx, node.y_m - my) <= tolerance);
}

function refreshSelected() {
    const obstacle = selected();
    const node = selectedNode();
    if (selectedId && !obstacle) selectedId = null;
    if (selectedNodeId != null && !node) selectedNodeId = null;
    const nextEditorSelectionSignature = node
        ? `node:${node.id}`
        : obstacle
          ? `rack:${obstacle.id}`
          : "";
    if (nextEditorSelectionSignature !== editorSelectionSignature) {
        editorSelectionSignature = nextEditorSelectionSignature;
        dirtyEditorFields.clear();
    }
    const fields = [
        "ob-name",
        "ob-x",
        "ob-y",
        "ob-width",
        "ob-depth",
        "ob-height",
        "ob-rotation",
        "ob-atten",
        "ob-products",
    ];
    fields.forEach((id) => {
        $(id).disabled = !obstacle;
    });
    $("rotate-rack-left").disabled = !obstacle;
    $("rotate-rack-right").disabled = !obstacle;
    $("save-obstacle").disabled = !obstacle;
    $("delete-obstacle").disabled = !obstacle;
    $("obstacle-empty").classList.toggle("hidden", Boolean(obstacle));
    $("obstacle-fields").classList.toggle("hidden", !obstacle);
    // State arrives over WebSocket every 100 ms. Keep locally edited values
    // intact until Save is pressed instead of replacing a field as soon as the
    // operator moves to the next input.
    const setValue = (id, value) => {
        if (document.activeElement !== $(id) && !dirtyEditorFields.has(id))
            $(id).value = value;
    };
    if (obstacle) {
        $("ob-width").max = state.map.width_m;
        $("ob-depth").max = state.map.height_m;
        $("ob-height").max = state.scene.scene.room.height ?? 2.7;
        setValue("ob-name", obstacle.label ?? obstacle.id);
        setValue("ob-x", Number(obstacle.x).toFixed(2));
        setValue("ob-y", Number(obstacle.y).toFixed(2));
        setValue("ob-width", Number(obstacle.sx).toFixed(2));
        setValue("ob-depth", Number(obstacle.sy).toFixed(2));
        setValue("ob-height", Number(obstacle.sz ?? 1.5).toFixed(2));
        setValue(
            "ob-rotation",
            ((Number(obstacle.rot ?? 0) * 180) / Math.PI).toFixed(1),
        );
        setValue("ob-atten", Number(obstacle.atten ?? 1));
        $("ob-atten-value").textContent = Number(obstacle.atten ?? 1).toFixed(
            2,
        );
        setValue(
            "ob-products",
            (obstacle.products ?? [])
                .map((product) => `${product.name}@${product.node_id}`)
                .join(", "),
        );
    }

    ["node-name", "node-type", "node-x", "node-y"].forEach((id) => {
        $(id).disabled = !node;
    });
    $("save-node").disabled = !node;
    $("delete-node").disabled = !node;
    $("node-empty").classList.toggle("hidden", Boolean(node));
    $("node-fields").classList.toggle("hidden", !node);
    if (node) {
        setValue("node-id", node.id);
        setValue("node-name", node.name);
        setValue("node-type", node.type ?? "waypoint");
        setValue("node-x", Number(node.x_m).toFixed(2));
        setValue("node-y", Number(node.y_m).toFixed(2));
        const connectionCount = state.graph.edges.filter(
            (edge) =>
                Number(edge.from) === Number(node.id) ||
                Number(edge.to) === Number(node.id),
        ).length;
        $("node-connections").textContent =
            `${connectionCount} VISIBLE CONNECTION${connectionCount === 1 ? "" : "S"}`;
    }
    const selection = node || obstacle;
    $("transformbar").classList.toggle(
        "hidden",
        !selection || !webgl || currentView !== "3d" || state.mission_active || visualSimulation.running || missionStarting,
    );
    if (selection)
        $("transform-selection").textContent = node
            ? `NODE ${node.id} · ${node.name}`
            : (obstacle.label ?? obstacle.id);
    setTransformMode(transformMode);
}

async function saveScene() {
    state = await request("/api/scene", {
        method: "POST",
        body: JSON.stringify(state.scene),
    });
    if (webgl) {
        webgl.staticSignature = "";
        webgl.graphSignature = "";
        webgl.routeSignature = "";
    }
    autoRouteSignature = "";
    syncNodeOptions();
    scheduleAutoRoute();
    drawEditor();
}

function syncTrolleyForm() {
    const dimensions = trolleyDimensions();
    const start = simulationStartPosition();
    [
        ["trolley-length", dimensions.length_m],
        ["trolley-width", dimensions.width_m],
        ["trolley-height", dimensions.height_m],
        ["trolley-start-x", start.x],
        ["trolley-start-y", start.y],
    ].forEach(([id, value]) => {
        if (document.activeElement !== $(id) && !dirtyTrolleyFields.has(id)) {
            $(id).value = Number(value).toFixed(3);
        }
    });
    const node = selectedStartNode();
    $("trolley-start-status").textContent =
        `NODE START MISI · ${node?.id ?? "—"} ${String(node?.name ?? "masuk").toUpperCase()}`;
}

async function saveTrolleyDimensions() {
    const length = numeric("trolley-length");
    const width = numeric("trolley-width");
    const height = numeric("trolley-height");
    if (![length, width, height].every(Number.isFinite) || length <= 0 || width <= 0 || height <= 0) {
        toast("Ukuran trolley ditolak", "Semua dimensi harus berupa angka lebih besar dari 0.", "error");
        return;
    }
    if (length > state.map.width_m || width > state.map.height_m || height > state.scene.scene.room.height) {
        toast("Ukuran trolley ditolak", "Trolley harus muat di dalam dimensi ruangan.", "error");
        return;
    }
    state.scene.scene.trolley = {
        ...(state.scene.scene.trolley ?? {}),
        length_m: length,
        width_m: width,
        height_m: height,
    };
    $("save-trolley-size").disabled = true;
    try {
        await saveScene();
        dirtyTrolleyFields.clear();
        syncTrolleyForm();
        rebuildTrolley3d();
        syncRobot();
        toast("Ukuran trolley tersimpan", `${length.toFixed(3)} × ${width.toFixed(3)} × ${height.toFixed(3)} m`);
    } catch (error) {
        toast("Ukuran trolley ditolak", error.message, "error");
        dirtyTrolleyFields.clear();
        await load();
    } finally {
        $("save-trolley-size").disabled = false;
    }
}

async function saveTrolleyStart(useCustom) {
    const trolley = state.scene.scene.trolley ?? {};
    if (useCustom) {
        const x = numeric("trolley-start-x");
        const y = numeric("trolley-start-y");
        if (!Number.isFinite(x) || !Number.isFinite(y) || x < 0 || y < 0 || x > state.map.width_m || y > state.map.height_m) {
            toast("Posisi awal ditolak", "Koordinat awal harus berada di dalam ruangan.", "error");
            return;
        }
        if (pointBlocked(x, y)) {
            toast("Posisi awal ditolak", "Koordinat awal berada di dalam area rack.", "error");
            return;
        }
        state.scene.scene.trolley = {
            ...trolley,
            start_mode: "custom",
            start_x_m: x,
            start_y_m: y,
        };
    } else {
        const entrance = entryNode();
        state.scene.scene.trolley = { ...trolley, start_mode: "node" };
        if (entrance) $("route-start").value = String(entrance.id);
        autoRouteSignature = "";
        scheduleAutoRoute();
    }
    try {
        await saveScene();
        dirtyTrolleyFields.clear();
        resetVisualSimulationToStart();
        syncTrolleyForm();
        syncRobot();
        toast(
            "Posisi awal tersimpan",
            useCustom ? "Trolley memakai koordinat custom." : "Trolley kembali ke node masuk.",
        );
    } catch (error) {
        dirtyTrolleyFields.clear();
        toast("Posisi awal ditolak", error.message, "error");
        await load();
    }
}

async function rotateSelectedRack(deltaDegrees) {
    const obstacle = selected();
    if (!obstacle) return;
    const previous = { ...obstacle };
    const fullTurn = Math.PI * 2;
    obstacle.rot =
        ((Number(obstacle.rot ?? 0) + (deltaDegrees * Math.PI) / 180 + Math.PI) %
            fullTurn) -
        Math.PI;
    const [extentX, extentY] = obstacleMapExtents(obstacle);
    if (
        extentX * 2 > Number(state.map.width_m) ||
        extentY * 2 > Number(state.map.height_m)
    ) {
        Object.assign(obstacle, previous);
        toast(
            "Rotasi ditolak",
            "Rak tidak muat pada ruangan dalam sudut tersebut.",
            "error",
        );
        return;
    }
    clampObstacleToMap(obstacle);
    try {
        await saveScene();
        dirtyEditorFields.delete("ob-x");
        dirtyEditorFields.delete("ob-y");
        dirtyEditorFields.delete("ob-rotation");
        refreshSelected();
        rebuildStatic3d();
        toast(
            "Rak diputar",
            `${selected()?.label ?? selectedId} · ${((Number(selected()?.rot ?? 0) * 180) / Math.PI).toFixed(0)}°`,
        );
    } catch (error) {
        Object.assign(obstacle, previous);
        toast("Rotasi ditolak", error.message, "error");
        await load();
    }
}

async function saveGraph() {
    state = await request("/api/graph", {
        method: "POST",
        body: JSON.stringify(state.graph),
    });
    nodeOptionSignature = "";
    autoRouteSignature = "";
    if (webgl) {
        webgl.staticSignature = "";
        webgl.graphSignature = "";
        webgl.routeSignature = "";
    }
    syncNodeOptions();
    ensureVisualSimulationStart();
    syncTrolleyForm();
    scheduleAutoRoute();
    refreshSelected();
    drawEditor();
    rebuildStatic3d();
    rebuildGraph3d();
    rebuildRoute3d();
}

function pointBlocked(x, y) {
    return obstacleList().some((obstacle) => {
        const angle = -Number(obstacle.rot ?? 0);
        const dx = x - Number(obstacle.x);
        const dy = y - Number(obstacle.y);
        const localX = dx * Math.cos(angle) - dy * Math.sin(angle);
        const localY = dx * Math.sin(angle) + dy * Math.cos(angle);
        return (
            Math.abs(localX) <= Number(obstacle.sx) / 2 &&
            Math.abs(localY) <= Number(obstacle.sy) / 2
        );
    });
}

function fitNodeGridForRoom(width, depth) {
    const nodes = nodeList();
    if (!nodes.length) return [];
    const ordered = [...nodes].sort(
        (first, second) => Number(first.id) - Number(second.id),
    );
    const columns = Math.ceil(Math.sqrt(ordered.length));
    const rows = Math.ceil(ordered.length / columns);
    const marginX = Math.min(1.5, width * 0.1);
    const marginY = Math.min(1.5, depth * 0.2);
    const xs =
        columns === 1
            ? [width / 2]
            : Array.from(
                  { length: columns },
                  (_, column) =>
                      marginX +
                      (column * (width - 2 * marginX)) / (columns - 1),
              );
    const idealYs =
        rows === 1
            ? [depth / 2]
            : Array.from(
                  { length: rows },
                  (_, row) =>
                      marginY + (row * (depth - 2 * marginY)) / (rows - 1),
              );
    const step = Math.max(0.05, Math.min(width, depth) / 80);
    const rowSpacing = Math.max(0.22, Math.min(width, depth) * 0.025);
    const fittedYs = [];
    const rowIsFree = (y) =>
        y >= 0 &&
        y <= depth &&
        fittedYs.every((previous) => Math.abs(y - previous) >= rowSpacing) &&
        xs.every((x) => !pointBlocked(x, y));

    idealYs.forEach((idealY) => {
        let fittedY = null;
        const maximumOffset = Math.max(idealY, depth - idealY);
        for (
            let offset = 0;
            offset <= maximumOffset + step && fittedY == null;
            offset += step
        ) {
            const candidates =
                offset === 0 ? [idealY] : [idealY + offset, idealY - offset];
            fittedY = candidates.find(rowIsFree) ?? null;
        }
        if (fittedY == null)
            throw new Error(
                "Ruangan tidak memiliki area bebas yang cukup untuk grid node.",
            );
        fittedYs.push(fittedY);
    });

    const positions = new Map(
        ordered.map((node, index) => [
            Number(node.id),
            {
                x_m: xs[index % columns],
                y_m: fittedYs[Math.floor(index / columns)],
            },
        ]),
    );
    return nodes.map((node) => ({
        ...node,
        ...positions.get(Number(node.id)),
    }));
}

async function addNode() {
    if (!state) return;
    const id = Math.max(0, ...nodeList().map((node) => Number(node.id))) + 1;
    let position = null;
    for (let y = 0.5; y < state.map.height_m && !position; y += 0.5) {
        for (let x = 0.5; x < state.map.width_m; x += 0.5) {
            if (
                !pointBlocked(x, y) &&
                nodeList().every(
                    (node) => Math.hypot(node.x_m - x, node.y_m - y) > 0.25,
                )
            ) {
                position = [x, y];
                break;
            }
        }
    }
    if (!position) {
        toast(
            "Node tidak dapat ditambahkan",
            "Tidak ada posisi kosong yang valid.",
            "error",
        );
        return;
    }
    state.graph.nodes.push({
        id,
        name: `node-${id}`,
        type: "waypoint",
        x_m: position[0],
        y_m: position[1],
    });
    selectedId = null;
    selectedNodeId = id;
    openTab("map");
    try {
        await saveGraph();
        toast(
            "Node ditambahkan",
            `Node ${id} siap dipindahkan atau diberi nama.`,
        );
    } catch (error) {
        toast("Node tidak dapat ditambahkan", error.message, "error");
        await load();
    }
}

async function resetNodePositions() {
    if (!nodeList().length) {
        toast(
            "Tidak ada node",
            "Tambahkan node navigasi terlebih dahulu.",
            "warning",
        );
        return;
    }
    $("reset-nodes").disabled = true;
    try {
        const candidate = {
            ...state.graph,
            nodes: fitNodeGridForRoom(
                Number(state.map.width_m),
                Number(state.map.height_m),
            ),
        };
        state = await request("/api/graph", {
            method: "POST",
            body: JSON.stringify(candidate),
        });
        route = null;
        nodeOptionSignature = "";
        autoRouteSignature = "";
        if (webgl) {
            webgl.staticSignature = "";
            webgl.graphSignature = "";
            webgl.routeSignature = "";
        }
        render();
        toast(
            "Posisi node di-reset",
            `${nodeList().length} node disesuaikan otomatis dengan ruangan.`,
        );
    } catch (error) {
        toast("Reset node ditolak", error.message, "error");
        await load();
    } finally {
        $("reset-nodes").disabled = false;
    }
}

async function addObstacle() {
    if (!state) return;
    const id = `rack-${Date.now()}`;
    const width = Math.min(1.2, state.map.width_m * 0.2);
    const depth = Math.min(0.6, state.map.height_m * 0.15);
    const height = Math.min(1.5, Number(state.scene.scene.room.height ?? 2.7));
    state.scene.scene.obstacles.push({
        id,
        label: `Rack ${obstacleList().length + 1}`,
        x: state.map.width_m / 2,
        y: state.map.height_m / 2,
        z: height / 2,
        sx: width,
        sy: depth,
        sz: height,
        rot: 0,
        atten: 1,
        products: [],
    });
    selectedId = id;
    selectedNodeId = null;
    openTab("map");
    try {
        await saveScene();
        refreshSelected();
        rebuildStatic3d();
        toast(
            "Rack ditambahkan",
            "Gunakan gizmo 3D atau input Inspector untuk mengaturnya.",
        );
    } catch (error) {
        state.scene.scene.obstacles = obstacleList().filter(
            (obstacle) => obstacle.id !== id,
        );
        selectedId = null;
        toast("Rack tidak dapat ditambahkan", error.message, "error");
    }
}

async function resizeRoom() {
    $("save-room").disabled = true;
    const width = numeric("room-width");
    const depth = numeric("room-depth");
    const height = numeric("room-height");
    const originalGraph = JSON.parse(JSON.stringify(state.graph));
    const shrinking =
        width < Number(state.map.width_m) || depth < Number(state.map.height_m);
    let graphPrefitted = false;
    let roomSaved = false;
    $("save-room").textContent = "VALIDATING…";
    try {
        // Keep resize compatible with a dashboard process that was started before
        // server-side auto-fit existed: shrink the graph first, then the room.
        if (shrinking) {
            const candidate = {
                ...state.graph,
                nodes: fitNodeGridForRoom(width, depth),
            };
            state = await request("/api/graph", {
                method: "POST",
                body: JSON.stringify(candidate),
            });
            graphPrefitted = true;
        }
        state = await request("/api/room", {
            method: "POST",
            body: JSON.stringify({
                width_m: width,
                depth_m: depth,
                room_height_m: height,
            }),
        });
        roomSaved = true;
        if (!shrinking) {
            const candidate = {
                ...state.graph,
                nodes: fitNodeGridForRoom(width, depth),
            };
            state = await request("/api/graph", {
                method: "POST",
                body: JSON.stringify(candidate),
            });
        }
        route = null;
        roomSignature = "";
        if (webgl) {
            webgl.staticSignature = "";
            webgl.graphSignature = "";
            webgl.routeSignature = "";
        }
        render();
        resetCamera();
        toast(
            "Room size tersimpan",
            `${state.map.width_m} × ${state.map.height_m} × ${state.scene.scene.room.height} m`,
        );
    } catch (error) {
        if (graphPrefitted && !roomSaved) {
            try {
                state = await request("/api/graph", {
                    method: "POST",
                    body: JSON.stringify(originalGraph),
                });
            } catch (restoreError) {
                console.error("Graph rollback failed", restoreError);
            }
        }
        toast("Room resize ditolak", error.message, "error");
    } finally {
        $("save-room").disabled = false;
        $("save-room").textContent = "SAVE ROOM SIZE";
    }
}

canvas.addEventListener("pointerdown", (event) => {
    if (!state || state.mission_active || visualSimulation.running || missionStarting) return;
    const rect = canvas.getBoundingClientRect();
    const [mx, my] = pxToM(
        ((event.clientX - rect.left) * canvas.width) / rect.width,
        ((event.clientY - rect.top) * canvas.height) / rect.height,
    );
    let obstacle = pick(mx, my);
    const activeObstacle = selected();
    if (activeObstacle) {
        const [activeLocalX, activeLocalY] = obstacleWorldToLocal(
            activeObstacle,
            mx,
            my,
        );
        const activeHandleTolerance = Math.max(
            0.14,
            Math.min(state.map.width_m, state.map.height_m) * 0.018,
        );
        const onActiveResizeHandle =
            Math.hypot(
                activeLocalX - Number(activeObstacle.sx) / 2,
                activeLocalY + Number(activeObstacle.sy) / 2,
            ) <= activeHandleTolerance;
        const onActiveRotationHandle =
            Math.hypot(
                activeLocalX,
                activeLocalY - (Number(activeObstacle.sy) / 2 + 0.4),
            ) <= activeHandleTolerance * 1.4;
        if (onActiveResizeHandle || onActiveRotationHandle) obstacle = activeObstacle;
    }
    const node = pickNode(mx, my);
    canvas.setPointerCapture(event.pointerId);
    if (node) {
        selectedNodeId = Number(node.id);
        selectedId = null;
        pointer = { mode: "node-move", mx, my, original: { ...node } };
        openTab("map");
    } else if (obstacle) {
        selectedId = obstacle.id;
        selectedNodeId = null;
        const [localX, localY] = obstacleWorldToLocal(obstacle, mx, my);
        const handleTolerance = Math.max(
            0.14,
            Math.min(state.map.width_m, state.map.height_m) * 0.018,
        );
        const nearResizeHandle =
            Math.hypot(
                localX - Number(obstacle.sx) / 2,
                localY + Number(obstacle.sy) / 2,
            ) <= handleTolerance;
        const nearRotationHandle =
            Math.hypot(
                localX,
                localY - (Number(obstacle.sy) / 2 + 0.4),
            ) <= handleTolerance * 1.4;
        pointer = {
            mode: nearRotationHandle
                ? "rotate"
                : nearResizeHandle
                  ? "resize"
                  : "move",
            mx,
            my,
            original: { ...obstacle },
        };
        openTab("map");
    } else {
        selectedId = null;
        selectedNodeId = null;
        pointer = { mode: "create", mx, my };
    }
    refreshSelected();
    drawEditor();
});

canvas.addEventListener("pointermove", (event) => {
    if (!pointer) return;
    const rect = canvas.getBoundingClientRect();
    const [mx, my] = pxToM(
        ((event.clientX - rect.left) * canvas.width) / rect.width,
        ((event.clientY - rect.top) * canvas.height) / rect.height,
    );
    const obstacle = selected();
    const node = selectedNode();
    if (pointer.mode === "move" && obstacle) {
        obstacle.x = pointer.original.x + mx - pointer.mx;
        obstacle.y = pointer.original.y + my - pointer.my;
        clampObstacleToMap(obstacle);
    } else if (pointer.mode === "resize" && obstacle) {
        const [localX, localY] = obstacleWorldToLocal(obstacle, mx, my);
        const previousWidth = obstacle.sx;
        const previousDepth = obstacle.sy;
        obstacle.sx = Math.max(0.1, Math.abs(localX) * 2);
        obstacle.sy = Math.max(0.1, Math.abs(localY) * 2);
        if (!obstacleFitsMap(obstacle)) {
            obstacle.sx = previousWidth;
            obstacle.sy = previousDepth;
        }
    } else if (pointer.mode === "rotate" && obstacle) {
        const rawAngle = Math.atan2(my - obstacle.y, mx - obstacle.x) - Math.PI / 2;
        const snap = Math.PI / 36;
        const previousRotation = obstacle.rot;
        obstacle.rot = Math.round(rawAngle / snap) * snap;
        if (!obstacleFitsMap(obstacle)) obstacle.rot = previousRotation;
    } else if (pointer.mode === "node-move" && node) {
        node.x_m = Math.max(
            0,
            Math.min(state.map.width_m, pointer.original.x_m + mx - pointer.mx),
        );
        node.y_m = Math.max(
            0,
            Math.min(
                state.map.height_m,
                pointer.original.y_m + my - pointer.my,
            ),
        );
    }
    drawEditor();
});

canvas.addEventListener("pointerup", async (event) => {
    if (!pointer) return;
    const rect = canvas.getBoundingClientRect();
    const [mx, my] = pxToM(
        ((event.clientX - rect.left) * canvas.width) / rect.width,
        ((event.clientY - rect.top) * canvas.height) / rect.height,
    );
    const operation = pointer.mode;
    if (
        operation === "create" &&
        Math.abs(mx - pointer.mx) > 0.1 &&
        Math.abs(my - pointer.my) > 0.1
    ) {
        const x = Math.min(mx, pointer.mx);
        const y = Math.min(my, pointer.my);
        const sx = Math.abs(mx - pointer.mx);
        const sy = Math.abs(my - pointer.my);
        const id = `rack-${Date.now()}`;
        state.scene.scene.obstacles.push({
            id,
            label: "Rak baru",
            x: x + sx / 2,
            y: y + sy / 2,
            z: 0.75,
            sx,
            sy,
            sz: 1.5,
            rot: 0,
            atten: 1,
            products: [],
        });
        selectedId = id;
        selectedNodeId = null;
        openTab("map");
        refreshSelected();
    }
    pointer = null;
    try {
        if (operation === "node-move") {
            await saveGraph();
            toast("Node tersimpan", "Posisi dan koneksi diperbarui.");
        } else {
            await saveScene();
            toast("Scene tersimpan", "Perubahan rak berhasil disimpan.");
        }
    } catch (error) {
        toast("Perubahan tidak dapat disimpan", error.message, "error");
        await load();
    }
});

function pointText(point) {
    if (
        !point ||
        !finite(point.x_m ?? point.x) ||
        !finite(point.y_m ?? point.y)
    )
        return "N/A";
    return `${Number(point.x_m ?? point.x).toFixed(2)}, ${Number(point.y_m ?? point.y).toFixed(2)}`;
}

function drawPidChart() {
    const chart = $("pid-chart");
    const context = chart.getContext("2d");
    const { width, height } = chart;
    context.fillStyle = "#0c1319";
    context.fillRect(0, 0, width, height);
    context.strokeStyle = "#26333e";
    context.lineWidth = 1;
    for (let row = 1; row < 4; row += 1) {
        const y = (row * height) / 4;
        context.beginPath();
        context.moveTo(0, y);
        context.lineTo(width, y);
        context.stroke();
    }
    if (pidHistory.length < 2) {
        context.fillStyle = "#65727d";
        context.font = "11px Inter, sans-serif";
        context.fillText("Menunggu wheel telemetry…", 14, height / 2);
        return;
    }
    const maximum = Math.max(
        20,
        ...pidHistory.flatMap((values) =>
            values.map((value) => Math.abs(value)),
        ),
    );
    ["#7fb8ff", "#6ad6c3", "#f5b85d", "#d995c5"].forEach((color, column) => {
        context.strokeStyle = color;
        context.lineWidth = column % 2 ? 2 : 1;
        context.beginPath();
        pidHistory.forEach((row, index) => {
            const x = (index * width) / (pidHistory.length - 1);
            const y = height / 2 - (row[column] / maximum) * height * 0.43;
            index ? context.lineTo(x, y) : context.moveTo(x, y);
        });
        context.stroke();
    });
}

const poseTrail = [];
let poseTrailTimestamp = -1;
function updatePoseOverlay() {
    if (!webgl?.poseWorld) return;
    webgl.routeWorld.visible = $("show-planned-route").checked;
    const t = state.telemetry ?? {};
    const odo = state.mode === "simulation" && t.source === "simulation_encoder" ? t.pose
        : t.encoder_healthy ? t.odometry_pose : null;
    if (odo && finite(odo.x_m) && finite(odo.y_m) && finite(t.timestamp_ms) && t.timestamp_ms !== poseTrailTimestamp) {
        if (t.timestamp_ms < poseTrailTimestamp) poseTrail.length = 0;
        poseTrailTimestamp = t.timestamp_ms;
        poseTrail.push(new THREE.Vector3(odo.x_m,0.11,odo.y_m));
        if (poseTrail.length > 300) poseTrail.shift();
    }
    clearGroup(webgl.poseWorld);
    const line = (points,color) => new THREE.Line(new THREE.BufferGeometry().setFromPoints(points),new THREE.LineBasicMaterial({color}));
    if ($("show-odometry-trail").checked && poseTrail.length > 1) webgl.poseWorld.add(line(poseTrail,0x46e0c4));
    const uwb = t.uwb_valid === true ? t.uwb_position : null;
    if (uwb && finite(uwb.x_m) && finite(uwb.y_m)) {
        const point = new THREE.Vector3(uwb.x_m,0.13,uwb.y_m);
        if ($("show-uwb").checked) {
            const marker = new THREE.Mesh(new THREE.SphereGeometry(.06,8,6),new THREE.MeshBasicMaterial({color:0x5f9cff}));
            marker.position.copy(point); webgl.poseWorld.add(marker);
        }
        if (odo && $("show-position-error").checked) webgl.poseWorld.add(line([new THREE.Vector3(odo.x_m,.13,odo.y_m),point],0xff6262));
    }
}

function setMotionTelemetry() {
    updatePoseOverlay();
    const t=state?.telemetry ?? {};
    const measured=(value,digits=3) => Number.isFinite(value)?value.toFixed(digits):"N/A";
    $("wheel-measurements").textContent=`Encoder counts L/R: ${measured(t.left?.encoder_counts,0)} / ${measured(t.right?.encoder_counts,0)} | wheel displacement L/R: ${measured(t.left?.displacement_m)} / ${measured(t.right?.displacement_m)} m | v ${measured(t.measured_linear_mps)} m/s | omega ${measured(t.measured_angular_radps)} rad/s`;
    const nav = state?.telemetry?.navigation;
    const output = $("motion-progress");
    if (output) output.textContent = nav?.route_id
        ? `${state.mode.toUpperCase()} | ${nav.execution_state} | route ${nav.route_id} | ${Number(nav.route_progress_m).toFixed(2)} / ${Number(nav.planned_distance_m).toFixed(2)} m (${Number(nav.progress_percent).toFixed(1)}%) | remaining ${Number(nav.remaining_distance_m).toFixed(2)} m | segment ${Number(nav.segment_progress_m).toFixed(2)} / ${Number(nav.segment_target_m).toFixed(2)} m | ${(Number(nav.elapsed_ms)/1000).toFixed(1)} s | heading error ${Number(state.telemetry.navigation.heading_error_rad).toFixed(3)} rad | cross-track ${Number(nav.cross_track_error_m).toFixed(3)} m | ${nav.execution_error ?? "none"}`
        : "N/A | awaiting executor telemetry";
    const table = $("route-segments");
    if (!table) return;
    table.replaceChildren();
    (route?.segments ?? []).forEach((segment,index) => {
        const row = document.createElement("tr");
        const status = !nav?.route_id ? "PLANNED" : nav.state === "ARRIVED" || index < nav.segment_index ? "DONE" : index === nav.segment_index ? nav.execution_state : "PENDING";
        [`${segment.from} | ${segment.to}`,segment.distance_m.toFixed(2),segment.cumulative_distance_m.toFixed(2),segment.heading_deg.toFixed(1),status].forEach((value) => {
            const cell = document.createElement("td"); cell.textContent=value; row.append(cell);
        });
        table.append(row);
    });
}

function setTelemetry() {
    setMotionTelemetry();
    const telemetry = state.telemetry ?? {};
    if(state.mode==="simulation" && ["ARRIVED","ERROR","EMERGENCY_STOP"].includes(telemetry.navigation?.state))
        visualSimulation.running=false;
    const simulationArrived =
        state.mode === "simulation" &&
        visualSimulation.waypoints.length > 0 &&
        visualSimulation.waypointIndex >= visualSimulation.waypoints.length;
    const navState = state.mode === "simulation" && telemetry.source !== "simulation_encoder"
        ? visualSimulation.running
            ? "SIMULATING"
            : simulationArrived
              ? "ARRIVED"
              : "READY"
        : String(["EMERGENCY_STOP", "ERROR"].includes(telemetry.navigation?.state)
            ? telemetry.navigation.state
            : telemetry.fault_stop === true ? "FAULT_STOP"
            : telemetry.navigation?.execution_state ?? telemetry.navigation?.state ?? telemetry.state ?? telemetry.mode ?? "IDLE");
    const routeDistance = telemetry.route_distance_m;
    const quality = telemetry.uwb_valid === false ? null : telemetry.uwb_quality ?? telemetry.position_quality ?? telemetry.quality;
    const odometry = telemetry.odometry_pose ?? telemetry.odometry;
    const uwb = telemetry.uwb_valid === false ? null : telemetry.uwb_position ?? telemetry.uwb;
    const navigation = currentPose();
    $("odo").textContent = pointText(odometry);
    $("uwb").textContent = pointText(uwb);
    $("nav").textContent = pointText(navigation);
    $("position-verification").textContent = state.mode === "simulation"
        ? "Simulasi encoder C++"
        : $("position-source").value === "real_uwb"
          ? telemetry.verified === true
              ? `SESUAI · selisih ${Number(telemetry.disagreement_m ?? 0).toFixed(2)} m`
              : telemetry.uwb_valid === false ? "UWB tidak valid/terlambat · motor berhenti"
                : "Encoder dan UWB tidak sesuai · motor berhenti"
          : state.device_config?.encoder_feedback_enabled === false ? "Pembacaan encoder nonaktif di firmware"
            : telemetry.wheel_timestamp_ms == null ? "Menunggu telemetri encoder"
              : (state.telemetry_age_ms?.wheel_telemetry ?? Infinity) > 1500 ? "Telemetri encoder terlambat"
                : telemetry.encoder_healthy === true ? "AS5600 kiri/kanan sehat"
                  : "Feedback AS5600 gagal · periksa diagnostik encoder";
    $("metric-state").textContent = navState.replaceAll("_", " ");
    $("metric-source").textContent = telemetry.source ?? state.mode;
    $("metric-pose").textContent = pointText(navigation ?? currentPose());
    $("metric-route").textContent = finite(routeDistance)
        ? `${Number(routeDistance).toFixed(2)} m`
        : route
          ? `${route.distance_m.toFixed(2)} m`
          : "—";
    $("metric-quality").textContent = finite(quality)
        ? `${Math.round(Number(quality) * 100)}%`
        : "N/A";
    $("metric-age").textContent = state.mode === "simulation"
        ? "encoder simulation"
        : state.connection.connected && state.connection.last_rx_age_ms != null
            ? `${state.connection.last_rx_age_ms} ms ago`
            : "belum ada sampel";

    const statusClass = /ERROR|ESTOP|LOST/.test(navState)
        ? "error"
        : /NAVIGATING|SIMULATING|READY|ARRIVED/.test(navState)
          ? "ready"
          : /WAIT|PLANNING/.test(navState)
            ? "warning"
            : "";
    $("navigation").className = `state-block ${statusClass}`;
    $("navigation").innerHTML =
        `<span class="state-indicator"></span><div><small>Status</small><strong>${escapeHtml(navState.replaceAll("_", " "))}</strong><p>${route ? `Preview ${route.nodes.join(" → ")}` : "Route belum aktif"}</p></div>`;

    const left = telemetry.left ?? {};
    const right = telemetry.right ?? {};
    if (
        [
            left.target_rpm,
            left.actual_rpm,
            right.target_rpm,
            right.actual_rpm,
        ].some(finite)
    ) {
        const wheelRow = (label, wheel) =>
            `<div class="wheel-row"><span>${label}</span><strong>${finite(wheel.target_rpm) ? Number(wheel.target_rpm).toFixed(1) : "—"} → ${finite(wheel.actual_rpm) ? Number(wheel.actual_rpm).toFixed(1) : "—"} RPM</strong><em>${finite(wheel.error_rpm) ? `Δ ${Number(wheel.error_rpm).toFixed(1)}` : "N/A"}</em></div>`;
        $("wheel-data").innerHTML =
            wheelRow("LEFT", left) + wheelRow("RIGHT", right);
    } else $("wheel-data").innerHTML = "<p>Wheel telemetry belum tersedia.</p>";
    if (
        [
            left.target_rpm,
            left.actual_rpm,
            right.target_rpm,
            right.actual_rpm,
        ].every((value) => Number.isFinite(value))
    ) {
        pidHistory.push([
            left.target_rpm,
            left.actual_rpm,
            right.target_rpm,
            right.actual_rpm,
        ]);
        if (pidHistory.length > 120) pidHistory.shift();
    }
    drawPidChart();
}

function setHardwareAvailability() {
    const hardwareMode = state.mode === "hardware";
    const simulationMode = state.mode === "simulation";
    const connected = hardwareMode && hardwareControlReady();
    const estop = state.telemetry?.navigation?.state === "EMERGENCY_STOP";
    $("reset-start-pose").hidden = !hardwareMode;
    $("reset-start-hint").hidden = !hardwareMode;
    $("reset-start-pose").disabled = !connected || missionStarting;
    $("release-estop").hidden = !hardwareMode || !estop;
    const navigationReason = !hardwareMode ? ""
        : !connected ? "START belum tersedia: hubungkan ESP32 dan tunggu telemetri terbaru."
        : estop ? `E-stop aktif (${state.telemetry?.fault_reason ?? "unknown"}). ${state.telemetry?.fault_reason === "right_tracking" ? "Feedback RPM roda kanan tidak mengikuti target. Periksa encoder kanan. " : ""}Klik RESET E-STOP setelah penyebab diperiksa; reset tidak memulai gerak.`
        : state.telemetry?.fault_stop === true ? `Motor berhenti: ${state.telemetry?.navigation?.execution_error && state.telemetry.navigation.execution_error !== "none" ? state.telemetry.navigation.execution_error : state.telemetry?.fault_reason ?? "unknown"}. E-stop tidak aktif. Tekan STOP NAVIGATION, lalu periksa penyebab dan posisi trolley sebelum menyiapkan misi ulang.`
        : state.telemetry?.navigation?.armed === true ? "ARM diterima perangkat. Klik START NAVIGATION dalam 5 detik."
        : state.telemetry?.source_mode === 1 ? "Mode mock UWB aktif. Untuk trolley fisik pilih Encoder odometry, klik APPLY SOURCE, lalu PREPARE MISSION pada posisi awal yang benar."
        : state.telemetry?.encoder_healthy === false ? (
            state.telemetry?.encoder_diagnostics?.left_read?.ok && state.telemetry?.encoder_diagnostics?.right_read?.ok &&
            (state.telemetry.encoder_diagnostics.left_status & 0x38) === 0x20 &&
            (state.telemetry.encoder_diagnostics.right_status & 0x38) === 0x20
                ? "Sensor terbaca, tetapi perhitungan posisi terputus. Letakkan trolley di node awal, lalu PREPARE MISSION untuk menetapkan ulang posisi."
                : "ARM belum siap: pembacaan encoder belum valid. Lihat diagnostik encoder.")
        : state.telemetry?.pose_reset_count === 0 ? "Pose awal belum disiapkan. Tempatkan trolley pada node start dan arah yang dipilih, lalu klik PREPARE MISSION sebelum ARM."
        : state.telemetry?.position_fresh === false ? "ARM belum siap: posisi belum valid/terbaru. Periksa sumber posisi dan PREPARE MISSION."
        : state.telemetry?.navigation?.destination_node === -1 ? "Tujuan belum dikirim ke perangkat. Pilih start dan tujuan, lalu klik PREPARE MISSION sebelum ARM."
        : "START menunggu ARM diterima perangkat. PREPARE MISSION, klik ARM, lalu START dalam 5 detik.";
    $("navigation-readiness").textContent = navigationReason;
    const serialTransport = $("transport").value === "serial";
    $("transport").disabled = !hardwareMode || connected;
    $("port").disabled = !hardwareMode || connected || !serialTransport;
    $("baud").disabled = !hardwareMode || connected || !serialTransport;
    $("refresh-ports").disabled = !hardwareMode || !serialTransport;
    $("connect").disabled = !hardwareMode || connected || (serialTransport && !$("port").value);
    $("disconnect").disabled = !hardwareMode || !state.connection.connected;
    const selectedSourceMode = ["encoder_odometry", "external_mock_uwb", "real_uwb"].indexOf($("position-source").value);
    const sourceReady = Number.isInteger(state.telemetry?.source_mode) &&
        state.telemetry.source_mode === selectedSourceMode;
    $("send-destination").disabled = simulationMode
        ? !route && !state.mission_active && !visualSimulation.running
        : !connected || estop || !route || state.mission_active || missionStarting || !sourceReady;
    $("send-destination").textContent = simulationMode
        ? visualSimulation.running || state.mission_active
            ? "STOP SIMULATION"
            : "START SIMULATION"
        : "PREPARE MISSION";
    $("start-manual").disabled = !connected;
    $("apply-position-source").disabled = !connected;
    $("set-pose").disabled = !connected;
    $("teleop-lock").classList.toggle("unlocked", connected);
    document
        .querySelectorAll("[data-command], [data-pid]")
        .forEach((button) => {
            button.disabled = !connected;
            if (button.dataset.command === "estop") {
                const known = connected && state.telemetry_age_ms?.telemetry <= 1500;
                button.disabled = !hardwareMode || !state.connection.connected;
                button.classList.toggle("estop-latched", known && estop);
                button.textContent = !known ? "■ E-STOP · ?" : estop ? "■ E-STOP AKTIF" : "■ E-STOP SIAP";
                button.setAttribute("aria-pressed", known ? String(estop) : "mixed");
                button.title = !known ? "Status E-stop belum terkonfirmasi."
                    : estop ? "E-stop terkunci. Klik LEPAS E-STOP di sebelahnya."
                    : "E-stop belum aktif. Klik untuk menghentikan dan mengunci motor (Space).";
            }
            if (button.dataset.command === "navigation.start")
                button.disabled = !connected || estop || state.telemetry?.navigation?.armed !== true;
            if (["navigation.arm", "navigation.resume"].includes(button.dataset.command))
                button.disabled = !connected || estop;
            if (["navigation.arm", "navigation.start", "navigation.resume"].includes(button.dataset.command))
                button.title = navigationReason;
            if (simulationMode && ["navigation.pause","navigation.resume","navigation.cancel"].includes(button.dataset.command))
                button.disabled = !visualSimulation.running;
        });
    document.querySelectorAll("[data-drive]").forEach((button) => {
        button.disabled = !connected;
    });
    const locked = Boolean(state.mission_active || visualSimulation.running || missionStarting);
    $("simulation-settings").hidden=!simulationMode;
    $("simulation-speed").disabled=!simulationMode || locked;
    $("reset-simulation").disabled=!simulationMode || missionStarting;
    if(state.simulation && document.activeElement!==$("simulation-speed")) {
        $("simulation-speed").value=state.simulation.speed_mps;
        $("simulation-speed-value").textContent=`${Number(state.simulation.speed_mps).toFixed(2)} m/s`;
    }
    if(state.simulation && document.activeElement!==$("simulation-time-scale")) $("simulation-time-scale").value=state.simulation.time_scale;
    ["route-start", "route-destination", "position-source", "view-editor"].forEach((id) => { $(id).disabled = locked; });
    $("apply-position-source").disabled = locked || !connected;
    $("set-pose").disabled = locked || !connected;
    document.querySelectorAll("#panel-map input, #panel-map select, #panel-map button, [data-add-obstacle], [data-transform]").forEach((element) => {
        if (locked) {
            if (element.dataset.missionWasDisabled === undefined)
                element.dataset.missionWasDisabled = String(element.disabled);
            element.disabled = true;
        } else if (element.dataset.missionWasDisabled !== undefined) {
            element.disabled = element.dataset.missionWasDisabled === "true";
            delete element.dataset.missionWasDisabled;
        }
    });
    if (webgl) {
        webgl.transform.enabled = !locked;
        if (locked) {
            webgl.transform.detach();
            $("transformbar").classList.add("hidden");
        }
    }
    canvas.style.pointerEvents = locked ? "none" : "auto";
}

function render() {
    if (!state) return;
    const remoteDashboard = Boolean(state.network?.remote_dashboard);
    const serialOption = $("transport").querySelector('option[value="serial"]');
    serialOption.hidden = remoteDashboard;
    serialOption.disabled = remoteDashboard;
    $("local-serial-hint").hidden = !remoteDashboard;
    if (remoteDashboard && $("transport").value === "serial") {
        $("transport").value = "mqtt";
        delete $("transport").dataset.userSelected;
    }
    const connected = Boolean(state.connection.connected);
    if (state.connection?.transport && $("transport").dataset.userSelected !== "true")
        $("transport").value = state.connection.transport;
    $("mode").value = state.mode;
    $("status").classList.toggle("connected", connected);
    $("status").innerHTML = connected
        ? "<i></i> ESP32 connected"
        : `<i></i> ${state.mode === "simulation" ? "Simulation ready" : "ESP32 disconnected"}`;
    $("connection-card").classList.toggle("connected", connected);
    $("connection-mini").classList.toggle("online", connected);
    $("connection-mini").innerHTML = connected
        ? "<i></i> ONLINE"
        : "<i></i> OFFLINE";
    $("connection-title").textContent = connected
        ? `Terhubung ke ${state.connection.endpoint ?? state.connection.port}`
        : "ESP32 tidak terhubung";
    $("connection").textContent = connected
        ? state.connection.transport === "mqtt"
            ? `Wi-Fi/MQTT · RX ${state.connection.last_rx_age_ms ?? "—"} ms`
            : `${state.connection.baud_rate} baud · RX ${state.connection.last_rx_age_ms ?? "—"} ms`
        : state.mode === "simulation"
          ? "Mode simulasi aktif"
          : state.connection.transport === "mqtt" && state.connection.broker_connected
            ? "Broker aktif · menunggu ESP32"
            : "Pilih koneksi untuk mulai";
    const urls = state.network?.dashboard_urls ?? [];
    $("network-hint").textContent = $("transport").value === "mqtt"
        ? state.network?.mqtt_external
            ? `Broker eksternal · ${state.connection?.endpoint ?? "menunggu koneksi"}`
            : `Broker otomatis · buka dari jaringan: ${urls[0] ?? "alamat LAN laptop port 8000"}`
        : "Mode USB langsung melalui COM port.";
    $("events").innerHTML = state.events.length
        ? state.events
              .map(
                  (event) =>
                      `<li><b>${escapeHtml(event.code)}</b> ${escapeHtml(event.message)}</li>`,
              )
              .join("")
        : "<li>Belum ada event.</li>";
    const nextRoomSignature = `${state.map.width_m}:${state.map.height_m}:${state.scene.scene.room.height ?? 2.7}`;
    if (nextRoomSignature !== roomSignature) {
        roomSignature = nextRoomSignature;
        $("room-width").value = state.map.width_m;
        $("room-depth").value = state.map.height_m;
        $("room-height").value = state.scene.scene.room.height ?? 2.7;
    }

    const configuration = state.device_config;
    if (configuration && configuration.revision !== configRevision) {
        configRevision = configuration.revision;
        ["left", "right", "heading"].forEach((side) =>
            ["kp", "ki", "kd"].forEach((gain) => {
                if (configuration[side]?.[gain] !== undefined)
                    $(`${side}-${gain}`).value = configuration[side][gain];
            }),
        );
        if (Number.isInteger(configuration.position_source))
            $("position-source").value =
                ["encoder_odometry", "external_mock_uwb", "real_uwb"][
                    configuration.position_source
                ] ?? "real_uwb";
    }
    syncNodeOptions();
    ensureVisualSimulationStart();
    syncTrolleyForm();
    scheduleAutoRoute();
    setHardwareAvailability();
    setTelemetry();
    refreshSelected();
    drawEditor();
    setHardwareAvailability();
    rebuildStatic3d();
    rebuildGraph3d();
    rebuildRoute3d();
    rebuildTrolley3d();
    syncRobot();
    const stale =
        state.mode === "hardware" &&
        (!telemetryReceivedAt ||
            performance.now() - telemetryReceivedAt > 1500);
    $("stale-warning").classList.toggle("visible", stale);
    frames += 1;
    const now = performance.now();
    if (now - lastUpdate > 1000) {
        $("footer").textContent =
            `UI ${frames} Hz · Telemetry ${state.connection.rx_lines ?? 0} RX · Config r${configRevision ?? "—"} · Protocol v${state.protocol_version}`;
        frames = 0;
        lastUpdate = now;
    }
}

function syncNodeOptions() {
    if (!state) return;
    const signature = JSON.stringify(
        nodeList().map((node) => [node.id, node.name, node.type]),
    );
    if (signature === nodeOptionSignature) return;
    nodeOptionSignature = signature;
    const start = $("route-start");
    const destination = $("route-destination");
    const previousStart = Number(start.value);
    const previousDestination = Number(destination.value);
    const options = nodeList()
        .map(
            (node) =>
                `<option value="${node.id}">${node.id} · ${escapeHtml(node.name ?? node.type)}</option>`,
        )
        .join("");
    start.innerHTML = options;
    destination.innerHTML = options;
    const ids = nodeList().map((node) => Number(node.id));
    if (!ids.length) return;
    const preferredStart = entryNode()?.id ?? ids[0];
    start.value = String(ids.includes(previousStart) ? previousStart : preferredStart);
    const preferredDestination =
        nodeList().find((node) => node.type === "destination")?.id ??
        ids.at(-1);
    destination.value = String(
        ids.includes(previousDestination)
            ? previousDestination
            : preferredDestination,
    );
    if (ids.length > 1 && start.value === destination.value)
        destination.value = String(
            ids.find((id) => String(id) !== start.value),
        );
}

function scheduleAutoRoute() {
    if (!state) return;
    if (state.mission_active || visualSimulation.running || missionStarting) return;
    const start = Number($("route-start").value);
    const destination = Number($("route-destination").value);
    if (!Number.isInteger(start) || !Number.isInteger(destination)) {
        clearTimeout(autoRouteTimer);
        route = null;
        $("route-result").textContent = "TAMBAHKAN NODE UNTUK MEMBENTUK JALUR";
        if (webgl) webgl.routeSignature = "";
        rebuildRoute3d();
        drawEditor();
        return;
    }
    const signature = JSON.stringify([
        start,
        destination,
        $("pose-heading").value,
        state.device_config,
        state.mode==="simulation" ? state.telemetry?.pose : null,
        state.graph.nodes,
        state.graph.edges,
        obstacleList(),
    ]);
    if (signature === autoRouteSignature) return;
    if (visualSimulation.running) stopVisualSimulation(false);
    clearTimeout(autoRouteTimer);
    autoRouteSignature = signature;
    const revision = ++autoRouteRevision;
    route = null;
    if (webgl) webgl.routeSignature = "";
    rebuildRoute3d();
    drawEditor();
    $("route-result").textContent = "MENGHITUNG JALUR TERCEPAT…";
    autoRouteTimer = setTimeout(async () => {
        try {
            const planned = await request("/api/route", {
                method: "POST",
                body: JSON.stringify({ start, destination, heading_rad: numeric("pose-heading") }),
            });
            if (revision !== autoRouteRevision) return;
            if (!Array.isArray(planned.segments) ||
                !Number.isFinite(planned.estimated_translation_time_s) ||
                !Number.isFinite(planned.estimated_mission_time_s)) {
                throw new Error("Backend dashboard masih versi lama. Restart dashboard, lalu tekan Ctrl+F5.");
            }
            route = planned;
            const byId = Object.fromEntries(
                nodeList().map((node) => [node.id, node]),
            );
            const path = route.nodes
                .map((id) => `${id} ${byId[id]?.name ?? ""}`.trim())
                .join(" → ");
            $("route-result").textContent =
                `${path} · ${route.distance_m.toFixed(2)} M · translation ≥ ${route.estimated_translation_time_s.toFixed(1)} s · mission estimate ${route.estimated_mission_time_s.toFixed(1)} s`;
        } catch (error) {
            if (revision !== autoRouteRevision) return;
            route = null;
            $("route-result").textContent =
                `PREVIEW RUTE GAGAL · ${error.message}`;
        }
        if (webgl) webgl.routeSignature = "";
        rebuildRoute3d();
        drawEditor();
        setHardwareAvailability();
    }, 120);
}

async function load() {
    state = await request("/api/state");
    recordStationReceipt();
    nodeOptionSignature = "";
    render();
    if (webgl && !cameraInitialized) {
        resize3d();
        resetCamera();
        cameraInitialized = true;
    }
}

async function control(type, extra = {}) {
    try {
        if (state?.mode==="simulation" && ["navigation.pause","navigation.resume","navigation.cancel","navigation.stop"].includes(type)) {
            const action=type.split(".")[1];
            const result=await request(`/api/simulation/${action}`,{method:"POST"});
            if (["cancel","stop"].includes(action)) { visualSimulation.running=false; state.mission_active=false; }
            return result;
        }
        const response = await request("/api/control", {
            method: "POST",
            body: JSON.stringify({ type, ...extra }),
        });
        if (type !== "motor.manual") toast("Perintah dikirim", type);
        return response;
    } catch (error) {
        if (type !== "motor.manual" || state?.connection?.connected)
            toast("Perintah gagal", error.message, "error");
        return null;
    }
}

async function ports() {
    if (state?.network?.remote_dashboard) {
        $("port").innerHTML = '<option value="">COM hanya tersedia di dashboard lokal</option>';
        return;
    }
    try {
        const list = await request("/api/ports");
        $("port").innerHTML =
            '<option value="">Pilih port COM</option>' +
            list
                .map(
                    (port) =>
                        `<option value="${escapeHtml(port.device)}">${escapeHtml(port.device)} · ${escapeHtml(port.description)}</option>`,
                )
                .join("");
        if (!list.length)
            toast(
                "Port tidak ditemukan",
                "Hubungkan ESP32 lalu tekan Refresh.",
                "warning",
            );
        setHardwareAvailability();
    } catch (error) {
        toast("Gagal membaca port", error.message, "error");
    }
}

function openTab(name) {
    document.querySelectorAll("[data-tab]").forEach((button) => {
        const active = button.dataset.tab === name;
        button.setAttribute("aria-selected", String(active));
        button.classList.toggle("active", active);
    });
    document.querySelectorAll(".tab-panel").forEach((panel) => {
        const active = panel.id === `panel-${name}`;
        panel.hidden = !active;
        panel.classList.toggle("active", active);
    });
}

function showView(kind) {
    if (kind === "editor" && (state?.mission_active || visualSimulation.running || missionStarting)) return;
    const editor = kind === "editor";
    currentView = editor ? "editor" : "3d";
    $("map3d").classList.toggle("hidden", editor);
    canvas.classList.toggle("hidden", !editor);
    $("editor-help").classList.toggle("hidden", !editor);
    $("view-3d").classList.toggle("active", !editor);
    $("view-editor").classList.toggle("active", editor);
    $("view-3d").setAttribute("aria-pressed", String(!editor));
    $("view-editor").setAttribute("aria-pressed", String(editor));
    if (editor) {
        $("transformbar").classList.add("hidden");
        drawEditor();
        openTab("map");
    } else {
        resize3d();
        resetCamera();
        attachSelectedObject();
        refreshSelected();
    }
}

function commandFromKeys() {
    const linear = numeric("linear");
    const turn = numeric("turn");
    let velocity = 0;
    let angular = 0;
    if (held.has("w")) velocity += linear;
    if (held.has("s")) velocity -= linear;
    if (held.has("a")) angular += turn;
    if (held.has("d")) angular -= turn;
    if (held.has("q")) {
        velocity = 0;
        angular += turn;
    }
    if (held.has("e")) {
        velocity = 0;
        angular -= turn;
    }
    return [velocity, angular];
}

function holdDrive(key, active) {
    if (!["w", "a", "s", "d", "q", "e"].includes(key)) return;
    if (active && !hardwareControlReady()) return;
    if (!active && !held.has(key)) return;
    active ? held.add(key) : held.delete(key);
    document
        .querySelector(`[data-drive="${key}"]`)
        ?.classList.toggle("active", active);
    if (!held.size)
        control("motor.manual", {
            linear_mps: 0,
            angular_radps: 0,
            heartbeat: true,
        });
}

function recordStationReceipt() {
    stationReceivedAt = performance.now();
    telemetryReceivedAt = state.connection?.connected && state.connection.last_rx_age_ms != null
        ? stationReceivedAt - state.connection.last_rx_age_ms : 0;
}

function hardwareControlReady() {
    return state?.mode === "hardware" && state.connection?.connected &&
        stationReceivedAt > 0 && performance.now() - stationReceivedAt <= 1500 &&
        telemetryReceivedAt > 0 && performance.now() - telemetryReceivedAt <= 1500;
}

function releaseDrive() {
    if (!held.size) return;
    held.clear();
    document.querySelectorAll("[data-drive]").forEach((button) => button.classList.remove("active"));
    control("motor.manual", { linear_mps: 0, angular_radps: 0 });
}

document
    .querySelectorAll("[data-tab]")
    .forEach((button) =>
        button.addEventListener("click", () => openTab(button.dataset.tab)),
    );
document.querySelectorAll("[data-open-tab]").forEach((button) =>
    button.addEventListener("click", () => {
        openTab(button.dataset.openTab);
        if (innerWidth <= 1180)
            $(`panel-${button.dataset.openTab}`).scrollIntoView({
                behavior: reducedMotion ? "auto" : "smooth",
                block: "start",
            });
    }),
);
$("view-3d").onclick = () => showView("3d");
$("view-editor").onclick = () => showView("editor");
$("fallback-editor").onclick = () => showView("editor");
$("reset-view").onclick = resetCamera;
$("camera-perspective").onclick = resetCamera;
$("camera-top").onclick = topCamera;
$("zoom-in").onclick = () => zoomCamera(0.84);
$("zoom-out").onclick = () => zoomCamera(1.18);
$("render-toggle").onclick = () => {
    renderingPaused = !renderingPaused;
    $("render-toggle").textContent = renderingPaused ? "▶ RESUME" : "Ⅱ PAUSE";
    $("render-toggle").classList.toggle("on", renderingPaused);
};
document
    .querySelectorAll("[data-open-editor]")
    .forEach((button) => (button.onclick = () => showView("editor")));
document
    .querySelectorAll("[data-add-obstacle]")
    .forEach((button) => (button.onclick = addObstacle));
$("add-obstacle").onclick = addObstacle;
document
    .querySelectorAll("[data-transform]")
    .forEach(
        (button) =>
            (button.onclick = () => setTransformMode(button.dataset.transform)),
    );
$("rotate-rack-left").onclick = () => rotateSelectedRack(-15);
$("rotate-rack-right").onclick = () => rotateSelectedRack(15);
$("save-room").onclick = resizeRoom;
$("save-trolley-size").onclick = saveTrolleyDimensions;
$("focus-trolley").onclick = focusTrolleyCamera;
$("set-custom-start").onclick = () => saveTrolleyStart(true);
$("use-entrance-start").onclick = () => saveTrolleyStart(false);
$("add-node").onclick = addNode;
$("reset-nodes").onclick = resetNodePositions;
$("refresh-ports").onclick = ports;
$("port").onchange = setHardwareAvailability;
$("transport").onchange = async () => {
    $("transport").dataset.userSelected = "true";
    setHardwareAvailability();
    if ($("transport").value === "serial") await ports();
};
$("mode").onchange = async () => {
    try {
        await stopVisualSimulation(false);
        await request(`/api/mode/${$("mode").value}`, { method: "POST" });
        await load();
        if (state.mode === "simulation") resetVisualSimulationToStart();
        if (state.mode === "hardware" && $("transport").value === "serial") await ports();
        toast("Mode diubah", $("mode").value.toUpperCase());
    } catch (error) {
        toast("Mode tidak dapat diubah", error.message, "error");
    }
};
$("connect").onclick = async () => {
    try {
        await request("/api/connect", {
            method: "POST",
            body: JSON.stringify({
                transport: $("transport").value,
                port: $("port").value,
                baud_rate: numeric("baud"),
            }),
        });
        delete $("transport").dataset.userSelected;
        toast("Koneksi dimulai", $("transport").value === "mqtt" ? "Wi-Fi / MQTT" : $("port").value);
        await load();
    } catch (error) {
        toast("Koneksi gagal", error.message, "error");
    }
};
$("disconnect").onclick = async () => {
    await request("/api/disconnect", { method: "POST" });
    toast("ESP32 diputus", "Motor command dinonaktifkan.");
    await load();
};
$("apply-position-source").onclick = () =>
    control("position.source", { source: $("position-source").value });
$("set-pose").onclick = () =>
    control("odometry.set_pose", {
        x_m: numeric("pose-x"),
        y_m: numeric("pose-y"),
        heading_rad: numeric("pose-heading"),
    });
$("route-start").onchange = () => {
    autoRouteSignature = "";
    if(!state.simulation?.has_position) resetVisualSimulationToStart();
    syncRobot();
    scheduleAutoRoute();
};
$("reset-start-pose").onclick = async () => {
    if (!hardwareControlReady() || missionStarting) return;
    const start = selectedStartNode();
    if (!start) return;
    const pose = { x_m: Number(start.x_m), y_m: Number(start.y_m), heading_rad: numeric("pose-heading") };
    if (!Object.values(pose).every(Number.isFinite)) return;
    missionStarting = true;
    releaseDrive();
    setHardwareAvailability();
    try {
        if (!await control("navigation.stop")) return;
        const deadline = performance.now() + 4000;
        let resetCount = null;
        let encoderResetCount = null;
        while (performance.now() < deadline) {
            await new Promise(resolve => setTimeout(resolve, 150));
            const snapshot = await request("/api/state");
            const t = snapshot.telemetry;
            if (!(snapshot.telemetry_age_ms?.wheel_telemetry <= 1000) || !t) continue;
            if (encoderResetCount !== null && Number(t.pose_reset_count) <= encoderResetCount) continue;
            if (!t.encoder_healthy) {
                const diagnostics = t.encoder_diagnostics;
                if (encoderResetCount === null && t.left?.target_rpm === 0 && t.right?.target_rpm === 0 &&
                    Math.abs(t.left?.actual_rpm) < .5 && Math.abs(t.right?.actual_rpm) < .5 &&
                    diagnostics?.left_read?.ok && diagnostics?.right_read?.ok) {
                    encoderResetCount = Number(t.pose_reset_count ?? 0);
                    if (!await control("encoder.zero")) return;
                }
                continue;
            }
            if (resetCount === null) {
                if (t.left?.target_rpm !== 0 || t.right?.target_rpm !== 0 ||
                    !(Math.abs(t.left?.actual_rpm) < .5) || !(Math.abs(t.right?.actual_rpm) < .5)) continue;
                resetCount = Number(t.pose_reset_count ?? 0);
                if (!await control("odometry.set_pose", pose)) return;
            } else if (Number(t.pose_reset_count) > resetCount && t.odometry_pose?.valid &&
                Math.hypot(t.odometry_pose.x_m - pose.x_m, t.odometry_pose.y_m - pose.y_m) < .05 &&
                Math.abs(Math.atan2(Math.sin(t.odometry_pose.heading_rad - pose.heading_rad),
                    Math.cos(t.odometry_pose.heading_rad - pose.heading_rad))) < .05) {
                state = snapshot;
                $("pose-x").value = pose.x_m;
                $("pose-y").value = pose.y_m;
                toast("Posisi awal direset", "Pose dikonfirmasi perangkat. PREPARE MISSION sebelum ARM dan START.");
                return;
            }
        }
        toast("Reset belum dikonfirmasi", "Pastikan motor berhenti dan encoder sehat, lalu coba lagi.", "warning");
    } catch (error) {
        toast("Reset posisi gagal", error.message, "error");
    } finally {
        missionStarting = false;
        setHardwareAvailability();
    }
};
$("route-destination").onchange = () => {
    autoRouteSignature = "";
    scheduleAutoRoute();
};
$("send-destination").onclick = async () => {
    if (state.mode === "simulation") {
        if (visualSimulation.running || state.mission_active) {
            stopVisualSimulation(false);
            toast("Simulasi dihentikan", "Posisi trolley dipertahankan.", "warning");
        } else {
            startVisualSimulation();
        }
        return;
    }
    if (missionStarting || state.mission_active) return;
    missionStarting = true;
    setHardwareAvailability();
    try {
    const start = selectedStartNode();
    if (!start || !route?.nodes?.length) return;
    const source = $("position-source").value;
    if (!Number.isInteger(state.telemetry?.source_mode) || state.telemetry.source_mode !==
        ["encoder_odometry", "external_mock_uwb", "real_uwb"].indexOf(source)) {
        toast("Sumber posisi belum aktif", "Tunggu telemetry source terbaru dari ESP32.", "warning");
        return;
    }
    if (source !== "external_mock_uwb") {
        const previousReset = Number(state.telemetry?.pose_reset_count ?? 0);
        const poseSent = await control("odometry.set_pose", {
            x_m: Number(start.x_m),
            y_m: Number(start.y_m),
            heading_rad: numeric("pose-heading"),
        });
        if (!poseSent) return;
        const deadline = performance.now() + 4000;
        let applied = false;
        let verified = source !== "real_uwb";
        while (performance.now() < deadline) {
            await new Promise((resolve) => setTimeout(resolve, 150));
            const snapshot = await request("/api/state");
            const pose = snapshot.telemetry?.odometry_pose;
            if (Number(snapshot.telemetry?.pose_reset_count) > previousReset &&
                pose?.valid && Math.hypot(Number(pose.x_m) - Number(start.x_m),
                    Number(pose.y_m) - Number(start.y_m)) < 0.05) {
                applied = true;
                if (source === "real_uwb") verified = snapshot.telemetry?.verified === true;
                if (verified) break;
            }
        }
        if (!applied) {
            toast("Persiapan belum selesai", "ESP32 belum mengonfirmasi pose baru. Lihat status pembacaan dan perhitungan encoder di diagnostik.", "error");
            return;
        }
        if (!verified) {
            toast("Start dibatalkan", "UWB belum cocok dengan pose encoder di node awal.", "error");
            return;
        }
    }
    await control("navigation.destination", {
        node_id: Number($("route-destination").value),
    });
    } catch (error) {
        toast("Misi gagal", error.message, "error");
    } finally {
        missionStarting = false;
        setHardwareAvailability();
    }
};
document
    .querySelectorAll("[data-command]")
    .forEach(
        (button) => (button.onclick = () => control(button.dataset.command)),
    );
document
    .querySelectorAll("[data-pid]")
    .forEach(
        (button) =>
            (button.onclick = () =>
                control("pid.set", {
                    motor: button.dataset.pid,
                    kp: numeric(`${button.dataset.pid}-kp`),
                    ki: numeric(`${button.dataset.pid}-ki`),
                    kd: numeric(`${button.dataset.pid}-kd`),
                })),
    );
$("linear").oninput = () => {
    $("linear-value").textContent = `${$("linear").value} m/s`;
};
$("turn").oninput = () => {
    $("turn-value").textContent = `${$("turn").value} rad/s`;
};
$("ob-atten").oninput = () => {
    $("ob-atten-value").textContent = Number($("ob-atten").value).toFixed(2);
};
[
    "ob-name",
    "ob-x",
    "ob-y",
    "ob-width",
    "ob-depth",
    "ob-height",
    "ob-rotation",
    "ob-atten",
    "ob-products",
].forEach((id) => {
    $(id).addEventListener("input", () => dirtyEditorFields.add(id));
    $(id).addEventListener("change", () => dirtyEditorFields.add(id));
});
[
    "trolley-length",
    "trolley-width",
    "trolley-height",
    "trolley-start-x",
    "trolley-start-y",
].forEach((id) => {
    $(id).addEventListener("input", () => dirtyTrolleyFields.add(id));
    $(id).addEventListener("change", () => dirtyTrolleyFields.add(id));
});
$("start-manual").onclick = () =>
    control("motor.manual", {
        linear_mps: 0,
        angular_radps: 0,
        heartbeat: true,
    });
$("save-node").onclick = async () => {
    const node = selectedNode();
    if (!node) return;
    node.name = $("node-name").value.trim();
    node.type = $("node-type").value;
    node.x_m = numeric("node-x");
    node.y_m = numeric("node-y");
    try {
        await saveGraph();
        toast("Node diperbarui", `${node.id} · ${node.name}`);
    } catch (error) {
        toast("Node tidak tersimpan", error.message, "error");
        await load();
    }
};
$("delete-node").onclick = async () => {
    const node = selectedNode();
    if (!node) return;
    const label = `${node.id} · ${node.name}`;
    webgl?.transform.detach();
    state.graph.nodes = nodeList().filter(
        (item) => Number(item.id) !== Number(node.id),
    );
    selectedNodeId = null;
    try {
        await saveGraph();
        toast("Node dihapus", label, "warning");
    } catch (error) {
        toast("Node tidak dapat dihapus", error.message, "error");
        await load();
    }
};
$("save-obstacle").onclick = async () => {
    try {
        const obstacle = selected();
        if (!obstacle) return;
        const width = numeric("ob-width");
        const depth = numeric("ob-depth");
        const height = numeric("ob-height");
        const x = numeric("ob-x");
        const y = numeric("ob-y");
        const rotation = (numeric("ob-rotation") * Math.PI) / 180;
        if (![width, depth, height, x, y, rotation].every(Number.isFinite)) {
            throw new Error(
                "Posisi dan ukuran rak harus berupa angka yang valid.",
            );
        }
        if (width <= 0 || depth <= 0 || height <= 0) {
            throw new Error(
                "Size X, Size Y, dan Height Z harus lebih besar dari 0.",
            );
        }
        const roomHeight = Number(state.scene.scene.room.height ?? 2.7);
        if (height > roomHeight) {
            throw new Error(
                `Height Z maksimal ${roomHeight.toFixed(2)} m sesuai tinggi ruangan.`,
            );
        }
        const extentX =
            (width * Math.abs(Math.cos(rotation)) +
                depth * Math.abs(Math.sin(rotation))) /
            2;
        const extentY =
            (width * Math.abs(Math.sin(rotation)) +
                depth * Math.abs(Math.cos(rotation))) /
            2;
        if (
            extentX * 2 > Number(state.map.width_m) ||
            extentY * 2 > Number(state.map.height_m)
        ) {
            throw new Error("Ukuran rak lebih besar daripada area ruangan.");
        }
        obstacle.label = $("ob-name").value.trim() || obstacle.id;
        // Keep a resized/rotated rack inside the floor automatically. This lets
        // Size X and Size Y be changed without a separate position correction.
        obstacle.x = Math.max(
            extentX,
            Math.min(Number(state.map.width_m) - extentX, x),
        );
        obstacle.y = Math.max(
            extentY,
            Math.min(Number(state.map.height_m) - extentY, y),
        );
        obstacle.sx = width;
        obstacle.sy = depth;
        obstacle.sz = height;
        obstacle.z = obstacle.sz / 2;
        obstacle.rot = rotation;
        obstacle.atten = numeric("ob-atten");
        obstacle.products = $("ob-products")
            .value.split(",")
            .map((value) => value.trim())
            .filter(Boolean)
            .map((entry, index) => {
                const split = entry.lastIndexOf("@");
                if (split < 1)
                    throw new Error("Produk harus memakai format nama@node");
                const name = entry.slice(0, split).trim();
                const node_id = Number(entry.slice(split + 1));
                if (!name || !Number.isInteger(node_id))
                    throw new Error("Produk harus memakai format nama@node");
                return {
                    id: `${obstacle.id}-product-${index + 1}`,
                    name,
                    node_id,
                };
            });
        await saveScene();
        dirtyEditorFields.clear();
        refreshSelected();
        rebuildStatic3d();
        toast("Rak diperbarui", obstacle.label);
    } catch (error) {
        toast("Rak tidak tersimpan", error.message, "error");
    }
};
$("delete-obstacle").onclick = async () => {
    const label = selected()?.label ?? selectedId;
    webgl?.transform.detach();
    state.scene.scene.obstacles = obstacleList().filter(
        (obstacle) => obstacle.id !== selectedId,
    );
    selectedId = null;
    refreshSelected();
    try {
        await saveScene();
        rebuildStatic3d();
        toast("Rak dihapus", label, "warning");
    } catch (error) {
        toast("Rak tidak dapat dihapus", error.message, "error");
        await load();
    }
};

document.querySelectorAll("[data-drive]").forEach((button) => {
    const key = button.dataset.drive;
    button.addEventListener("pointerdown", (event) => {
        event.preventDefault();
        button.setPointerCapture(event.pointerId);
        holdDrive(key, true);
    });
    ["pointerup", "pointercancel", "lostpointercapture"].forEach((name) =>
        button.addEventListener(name, () => holdDrive(key, false)),
    );
});
window.addEventListener("keydown", (event) => {
    const key = event.key.toLowerCase();
    if (
        key === "h" &&
        !["INPUT", "TEXTAREA", "SELECT"].includes(
            document.activeElement?.tagName,
        )
    ) {
        event.preventDefault();
        resetCamera();
        return;
    }
    if (event.code === "Space") {
        if (state?.connection?.connected) {
            event.preventDefault();
            control("estop");
        }
        return;
    }
    if (
        ["w", "a", "s", "d", "q", "e"].includes(key) &&
        hardwareControlReady() &&
        !event.ctrlKey && !event.altKey && !event.metaKey &&
        !document.activeElement?.closest("input, textarea, select, [contenteditable]")
    ) {
        holdDrive(key, true);
        event.preventDefault();
    }
});
window.addEventListener("keyup", (event) =>
    holdDrive(event.key.toLowerCase(), false),
);
window.addEventListener("blur", releaseDrive);
document.addEventListener("visibilitychange", () => {
    if (document.hidden) releaseDrive();
});
setInterval(() => {
    if (state) {
        const stale = state.mode === "hardware" && !hardwareControlReady();
        $("stale-warning").classList.toggle("visible", stale);
        if (stale) {
            releaseDrive();
            setHardwareAvailability();
        }
    }
    if (!held.size) return;
    const [linear_mps, angular_radps] = commandFromKeys();
    control("motor.manual", { linear_mps, angular_radps, heartbeat: true });
}, 100);
setInterval(() => {
    $("clock").textContent = new Date().toLocaleTimeString("id-ID", {
        hour12: false,
    });
}, 1000);

let stationSocket = null;
let stationReconnectTimer = null;
let socketReceivedAt = 0;

function connectWebsocket() {
    clearTimeout(stationReconnectTimer);
    if (stationSocket) {
        stationSocket.onclose = null;
        stationSocket.onmessage = null;
        stationSocket.onerror = null;
        stationSocket.close();
    }
    stationReceivedAt = 0;
    releaseDrive();
    const socket = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
    stationSocket = socket;
    socketReceivedAt = performance.now();
    socket.onmessage = (event) => {
        if (socket !== stationSocket) return;
        state = JSON.parse(event.data);
        socketReceivedAt = performance.now();
        recordStationReceipt();
        if (!hardwareControlReady()) releaseDrive();
        render();
    };
    socket.onclose = () => {
        if (socket !== stationSocket) return;
        stationSocket = null;
        stationReceivedAt = 0;
        releaseDrive();
        if (state) setHardwareAvailability();
        stationReconnectTimer = setTimeout(connectWebsocket, 1400);
    };
    socket.onerror = () => socket.close();
}

function recoverStalledWebsocket() {
    // A suspended tab or half-open connection may never emit onclose.
    if (stationSocket && performance.now() - socketReceivedAt > 4000)
        connectWebsocket();
}
setInterval(recoverStalledWebsocket, 1000);
document.addEventListener("visibilitychange", () => {
    if (!document.hidden) recoverStalledWebsocket();
});

initWebgl();
load()
    .then(() => {
        const query = new URLSearchParams(location.search);
        const initialTab = query.get("tab");
        if (["mission", "drive", "diagnostics", "map"].includes(initialTab))
            openTab(initialTab);
        const initialSelection = query.get("select");
        if (
            initialSelection &&
            obstacleList().some((obstacle) => obstacle.id === initialSelection)
        ) {
            selectedId = initialSelection;
            selectedNodeId = null;
            refreshSelected();
            rebuildStatic3d();
        }
        const initialNode = Number(query.get("node"));
        if (
            Number.isInteger(initialNode) &&
            nodeList().some((node) => Number(node.id) === initialNode)
        ) {
            selectedId = null;
            selectedNodeId = initialNode;
            refreshSelected();
            rebuildStatic3d();
        }
        if (query.get("view") === "editor") showView("editor");
        const boot = $("boot-screen");
        boot.classList.add("done");
        setTimeout(() => boot.remove(), reducedMotion ? 10 : 320);
        if (state.mode === "hardware") ports();
        connectWebsocket();
    })
    .catch((error) => {
        $("boot-screen").classList.add("done");
        toast("Dashboard gagal dimuat", error.message, "error");
    });

["show-node-labels", "show-coordinates", "show-edge-distances"].forEach((id) => {
    $(id).onchange = () => { rebuildStatic3d(); rebuildGraph3d(); };
});
["show-planned-route", "show-odometry-trail", "show-uwb", "show-position-error"].forEach((id) => {
    $(id).onchange = updatePoseOverlay;
});
$("pose-heading").onchange = scheduleAutoRoute;
async function saveSimulationSettings() {
    const settings=await request("/api/simulation/settings",{method:"POST",body:JSON.stringify({
        speed_mps:numeric("simulation-speed"),time_scale:numeric("simulation-time-scale")})});
    state.simulation={...state.simulation,...settings};
    return settings;
}
$("simulation-speed").oninput=()=> { $("simulation-speed-value").textContent=`${numeric("simulation-speed").toFixed(2)} m/s`; };
["simulation-speed","simulation-time-scale"].forEach(id=>{
    $(id).onchange=async()=>{
        try { await saveSimulationSettings(); autoRouteSignature=""; scheduleAutoRoute(); }
        catch(error) { toast("Pengaturan simulasi gagal",error.message,"error"); }
    };
});
$("reset-simulation").onclick=async()=>{
    try {
        await visualSimulation.startRequest;
        await request("/api/simulation/reset",{method:"POST"});
        state=await request("/api/state");
        resetVisualSimulationToStart(); poseTrail.length=0;
        autoRouteSignature=""; syncRobot(); scheduleAutoRoute(); setHardwareAvailability();
    } catch(error) { toast("Reset simulasi gagal",error.message,"error"); }
};
$("save-navigation-scene").onclick = async () => {
    try {
        const result = await request("/api/navigation/scene", {method:"POST"});
        toast("Map snapshot saved", result.message);
    } catch (error) { toast("Map snapshot failed",error.message,"error"); }
};
