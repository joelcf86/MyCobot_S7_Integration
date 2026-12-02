

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import URDFLoader from 'urdf-loader';

const container = document.getElementById('viewer');
const status = document.getElementById('status');
const controlsContainer = document.getElementById('joint-controls');

let currentAngles = [0, 0, 0, 0, 0, 0];
let targetAngles = [0, 0, 0, 0, 0, 0];

const movementSpeed = 45.0; // Ajustable

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x101820);

const camera = new THREE.PerspectiveCamera(
    45,
    container.clientWidth / container.clientHeight,
    0.01,
    10
);

camera.position.set(0.45, 0.35, 0.45);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
renderer.setSize(container.clientWidth, container.clientHeight);
renderer.outputColorSpace = THREE.SRGBColorSpace;
container.appendChild(renderer.domElement);

scene.add(new THREE.HemisphereLight(0xffffff, 0x404050, 2));

const light = new THREE.DirectionalLight(0xffffff, 2);
light.position.set(2, 3, 4);
scene.add(light);

scene.add(new THREE.GridHelper(1, 20, 0x526477, 0x263746));
scene.add(new THREE.AxesHelper(0.2));

const orbit = new OrbitControls(camera, renderer.domElement);
orbit.target.set(0, 0.12, 0);
orbit.enableDamping = true;

const loader = new URDFLoader();

loader.packages = {
    mycobot_description: '/models/mycobot_280_m5'
};

let robot = null;

function inspectRobotTransforms() {
    robot.updateMatrixWorld(true);

    console.table(
        Object.entries(robot.links).map(([name, link]) => {
            const p = new THREE.Vector3();
            link.getWorldPosition(p);

            return {
                link: name,
                x: p.x,
                y: p.y,
                z: p.z,
                valid: [p.x, p.y, p.z].every(Number.isFinite)
            };
        })
    );
}

function updateCoordinates() {
    if (!robot) return;

    robot.updateMatrixWorld(true);

    const linkNames = [
        'joint1',
        'joint2',
        'joint3',
        'joint4',
        'joint5',
        'joint6'
    ];

    linkNames.forEach((name, index) => {
        const link = robot.links[name];

        if (!link) return;

        // Obtener posición global del enlace
        const position = new THREE.Vector3();
        link.getWorldPosition(position);

        // Convertir a coordenadas relativas a la base del robot
        robot.worldToLocal(position);

        document.getElementById(`coord-${index + 1}`).textContent =
            `[${position.x.toFixed(3)}, ${position.y.toFixed(3)}, ${position.z.toFixed(3)}]`;
    });
}

const jointNames = [
    'joint2_to_joint1',
    'joint3_to_joint2',
    'joint4_to_joint3',
    'joint5_to_joint4',
    'joint6_to_joint5',
    'joint6output_to_joint6'
];

const jointLabels = [
    'EJE 1',
    'EJE 2',
    'EJE 3',
    'EJE 4',
    'EJE 5',
    'EJE 6'
];

const degrees = radians => radians * 180 / Math.PI;
const radians = degrees => degrees * Math.PI / 180;

let controlMode = 'simulation';
let plcSocket = null;
let reconnectTimer = null;

function setControlMode(mode) {
    if (!robot) return;

    controlMode = mode;

    const simulationButton = document.getElementById('mode-simulation');
    const plcButton = document.getElementById('mode-plc');

    simulationButton.classList.toggle('active', mode === 'simulation');
    plcButton.classList.toggle('active', mode === 'plc');

    const sliders = controlsContainer.querySelectorAll('input[type="range"]');

    sliders.forEach(slider => {
        slider.disabled = mode === 'plc';
    });

    const homeButton = document.getElementById('home-button');
    homeButton.disabled = mode === 'plc';

    const modeLabel = document.getElementById('cell-mode');
    if (modeLabel) modeLabel.textContent = mode === 'plc' ? 'PLC' : 'SIMULACIÓN';

    if (mode === 'plc') {
        connectPLC();
    } else {
        disconnectPLC();
        status.textContent = 'MODELO CARGADO · SIMULACIÓN';
    }
}

function wsUrl() {
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    // Mismo origen: en producción lo sirve FastAPI y en desarrollo lo proxya Vite.
    return `${protocol}//${window.location.host}/ws`;
}

function connectPLC() {
    if (plcSocket && plcSocket.readyState === WebSocket.OPEN) {
        return;
    }

    plcSocket = new WebSocket(wsUrl());

    status.textContent = 'CONECTANDO CON EL SERVIDOR...';

    plcSocket.onopen = () => {
        status.textContent = 'PLC CONECTADO · CONTROL EXTERNO';
        console.log('WebSocket conectado:', plcSocket.url);
    };

    plcSocket.onmessage = event => {
        if (controlMode !== 'plc' || !robot) return;

        try {
            const data = JSON.parse(event.data);

            renderCellState(data);

            if (!Array.isArray(data.joints) || data.joints.length !== 6) {
                console.error('Datos articulares inválidos:', data);
                return;
            }

            updateRobotFromPLC(data.joints);

        } catch (error) {
            console.error('Error procesando datos del servidor:', error);
        }
    };

    plcSocket.onerror = error => {
        console.error('Error WebSocket:', error);
        status.textContent = 'ERROR DE COMUNICACIÓN';
    };

    plcSocket.onclose = () => {
        plcSocket = null;
        if (controlMode === 'plc') {
            status.textContent = 'SERVIDOR DESCONECTADO · RECONECTANDO';
            scheduleReconnect();
        }
        console.log('WebSocket desconectado');
    };
}

function scheduleReconnect() {
    if (controlMode !== 'plc' || reconnectTimer) return;
    reconnectTimer = window.setTimeout(() => {
        reconnectTimer = null;
        if (controlMode === 'plc') connectPLC();
    }, 2000);
}

function disconnectPLC() {
    if (reconnectTimer) {
        window.clearTimeout(reconnectTimer);
        reconnectTimer = null;
    }
    if (plcSocket) {
        const socket = plcSocket;
        plcSocket = null;
        socket.onclose = null;
        socket.close();
    }
}

function format(value, fallback = '—') {
    return value === null || value === undefined || value === '' ? fallback : value;
}

function renderCellState(data) {
    const set = (id, text) => {
        const element = document.getElementById(id);
        if (element) element.textContent = text;
    };

    set('cell-status', format(data.status));
    set('cell-error', format(data.error));
    set('cell-cmd', format(data.last_command));
    set('cell-seq', format(data.ack_sequence));

    const heartbeatAge = data.robot_heartbeat_age_s;
    set('cell-hb', heartbeatAge === null || heartbeatAge === undefined
        ? '—'
        : `${Number(heartbeatAge).toFixed(1)} s`);

    const link = document.getElementById('cell-link');
    if (link) {
        link.textContent = data.connected ? 'ONLINE' : 'SIN ENLACE';
        link.dataset.state = data.connected ? 'ok' : 'bad';
        link.title = format(data.error_detail, '');
    }
}

function updateRobotFromPLC(angles) {

    const newAngles = angles.map(Number);

    if (newAngles.length !== 6 ||
        !newAngles.every(Number.isFinite)) return;

    // Inicializar en la primera recepción
    if (currentAngles === null) {
        currentAngles = [...newAngles];
    }

    // Actualizar objetivos
    targetAngles = [...newAngles];

    // Actualizar sliders y etiquetas
    jointNames.forEach((name, index) => {

        const slider = document.getElementById(`slider-${index}`);
        const value = document.getElementById(`value-${index}`);

        if (slider) slider.value = targetAngles[index];

        if (value) {
            value.textContent = `${targetAngles[index].toFixed(1)}°`;
        }
    });
}

function updatePLCInterpolation(deltaTime) {

    if (controlMode !== 'plc' || !robot || !currentAngles) return;

    let moving = false;

    jointNames.forEach((name, index) => {

        const difference = targetAngles[index] - currentAngles[index];

        const maxStep = movementSpeed * deltaTime;

        if (Math.abs(difference) <= maxStep) {
            currentAngles[index] = targetAngles[index];
        } else {
            currentAngles[index] += Math.sign(difference) * maxStep;
            moving = true;
        }

        const joint = robot.joints[name];

        if (joint) {
            joint.setJointValue(radians(currentAngles[index]));
        }
    });

        robot.updateMatrixWorld(true);

        if (moving) {
            updateCoordinates();
}}

loader.load(
    '/models/mycobot_280_m5/mycobot_280_m5.urdf',

    loadedRobot => {
        robot = loadedRobot;
        robot.rotation.x = -Math.PI / 2;

        scene.add(robot);
        robot.updateMatrixWorld(true);

        console.log('TRANSFORMACIONES INICIALES');

        [
            'g_base',
            'joint1',
            'joint2',
            'joint3',
            'joint4',
            'joint5',
            'joint6',
            'joint6_flange'
        ].forEach(name => {
            const link = robot.links[name];

            if (!link) {
                console.log(name, 'NO ENCONTRADO');
                return;
            }

            const position = new THREE.Vector3();
            link.getWorldPosition(position);

            console.log(name, {
                localPosition: link.position.toArray(),
                worldPosition: position.toArray(),
                visible: link.visible
            });
        });
        window.robot = robot;
        window.inspectRobotTransforms = inspectRobotTransforms;
        createJointControls();

        status.textContent = 'MODELO CARGADO · SIMULACIÓN';
        console.log('Articulaciones:', Object.keys(robot.joints));
    },

    undefined,

    error => {
        console.error('Error URDF:', error);
        status.textContent = 'ERROR AL CARGAR EL MODELO';
    }
);

function createJointControls() {
    controlsContainer.innerHTML = '';
    const modeSelector = document.createElement('div');

    modeSelector.className = 'mode-selector';

    modeSelector.innerHTML = `
        <button id="mode-simulation" class="active">
            SIMULACIÓN
        </button>

        <button id="mode-plc">
            PLC
        </button>
    `;

    controlsContainer.appendChild(modeSelector);

    document.getElementById('mode-simulation')
        .addEventListener('click', () => setControlMode('simulation'));

    document.getElementById('mode-plc')
        .addEventListener('click', () => setControlMode('plc'));
        jointNames.forEach((name, index) => {
            const joint = robot.joints[name];

        if (!joint || joint.jointType !== 'revolute') {
            console.error('Articulación no válida:', name);
            return;
        }

        const min = degrees(joint.limit.lower);
        const max = degrees(joint.limit.upper);

        const item = document.createElement('div');
        item.className = 'joint';

        item.innerHTML = `
            <div class="joint-header">
                <span>${jointLabels[index]}</span>
                <span class="joint-value" id="value-${index}">0.0°</span>
            </div>

            <input
                type="range"
                id="slider-${index}"
                min="${min}"
                max="${max}"
                step="0.1"
                value="0"
            >

            <div class="limits">
                <span>${min.toFixed(1)}°</span>
                <span>${max.toFixed(1)}°</span>
            </div>
        `;

        controlsContainer.appendChild(item);

        const slider = item.querySelector('input');

        slider.addEventListener('input', () => {
            const angle = Number(slider.value);
            const angleRad = radians(angle);

            console.group(`DIAGNÓSTICO ${name}`);

            console.log('Ángulo:', angle);
            console.log('Radianes:', angleRad);
            console.log('Eje:', joint.axis?.toArray());
            console.log('Quaternion antes:', joint.quaternion.toArray());

            joint.setJointValue(angleRad);

            console.log('Quaternion después:', joint.quaternion.toArray());

            robot.updateMatrixWorld(true);

            const child = joint.children[0];

            if (child) {
                const position = new THREE.Vector3();
                child.getWorldPosition(position);

                console.log('Enlace hijo:', child.name);
                console.log('Posición local:', child.position.toArray());
                console.log('Posición global:', position.toArray());
            }

            console.groupEnd();

            document.getElementById(`value-${index}`)
                .textContent = `${angle.toFixed(1)}°`;
            updateCoordinates();
        });
    });
}

document.getElementById('home-button').addEventListener('click', () => {
    if (!robot) return;

    jointNames.forEach((name, index) => {
        const joint = robot.joints[name];

        joint.setJointValue(0);

        document.getElementById(`slider-${index}`).value = 0;
        document.getElementById(`value-${index}`).textContent = '0.0°';
    });
    updateCoordinates();
});

document.getElementById('diagnostic-button')
    .addEventListener('click', inspectRobotTransforms);

let previousTime = 0;

function animate(time = 0) {

    requestAnimationFrame(animate);

    const deltaTime = previousTime === 0
        ? 0
        : Math.min((time - previousTime) / 1000, 0.05);

    previousTime = time;

    // Interpolación de articulaciones
    updatePLCInterpolation(deltaTime);

    orbit.update();
    renderer.render(scene, camera);
}

animate();

window.addEventListener('resize', () => {
    camera.aspect = container.clientWidth / container.clientHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(container.clientWidth, container.clientHeight);
});

