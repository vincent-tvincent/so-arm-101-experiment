(() => {
  const protocol = window.location.protocol === "https:" ? "wss" : "ws";
  const socket = new WebSocket(`${protocol}://${window.location.host}/ws`);
  const held = new Set();
  let sequence = 0;
  let controlChallenge = null;
  let role = "observer";
  let authenticated = false;
  let latest = null;
  let cameraCatalogSignature = "";
  const poseView = { yaw: -0.68, pitch: 0.42, zoom: 1.0 };
  let poseDrag = null;
  const cameraSelectionDirty = new Set();
  const wristViewTargetKeys = {
    KeyR: "minus_90",
    KeyE: "plus_90",
    KeyT: "reference",
  };
  const speedProfileLevels = { fine: 1, normal: 2, coarse: 3, fast: 4, maximum: 5 };
  const controlledCodes = ["KeyB", "KeyD", "KeyE", "KeyF", "KeyG", "KeyH", "KeyI", "KeyJ", "KeyK", "KeyL", "KeyM", "KeyN", "KeyO", "KeyP", "KeyR", "KeyS", "KeyT", "KeyU", "Digit1", "Digit2", "Digit3", "Digit4", "Digit5", "BracketLeft", "BracketRight", "ShiftLeft", "KeyX", "Space", "Tab", "Enter", "Backspace", "KeyV", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Escape"];

  const el = (id) => document.getElementById(id);
  const keyboardPanel = el("keyboard-control-panel");
  const send = (payload) => {
    if (socket.readyState === WebSocket.OPEN) {
      socket.send(JSON.stringify(payload));
    }
  };
  const sequenced = (type, extra = {}) => send({
    type,
    sequence: sequence++,
    ...(controlChallenge ? { control_challenge: controlChallenge } : {}),
    ...extra,
  });

  socket.addEventListener("message", (event) => {
    const message = JSON.parse(event.data);
    if (message.type === "client_role") {
      if (message.control_challenge) controlChallenge = message.control_challenge;
      authenticated = true;
      role = message.role;
      el("role").textContent = role === "control" ? "Control lease" : "Observer only";
      el("take-control").hidden = role === "control";
      el("arm").disabled = true;
      if (role !== "control") {
        held.clear();
        document.querySelectorAll(".jog-button.active").forEach((button) => button.classList.remove("active"));
      }
      if (role === "control") keyboardPanel.focus({ preventScroll: true });
      return;
    }
    if (message.type === "protocol_error" || message.type === "control_error") {
      el("decision").textContent = `${message.type === "control_error" ? "CONTROL_ERROR" : "INPUT_REJECTED"}: ${message.message}`;
      return;
    }
    if (message.type === "session_snapshot") {
      if (message.control_challenge) controlChallenge = message.control_challenge;
      latest = message;
      render(message);
    }
  });
  socket.addEventListener("close", () => {
    authenticated = false;
    role = "observer";
    controlChallenge = null;
    held.clear();
    document.querySelectorAll(".jog-button.active").forEach((button) => button.classList.remove("active"));
    el("role").textContent = "Disconnected";
    el("heartbeat").textContent = "Input disconnected";
    el("heartbeat").className = "pill danger";
    el("decision").textContent = "INPUT_DISCONNECTED: reload the dashboard and explicitly Take control again.";
  });

  function updateCameraSetup(state) {
    const catalog = state.camera_catalog || [];
    const isPhysicalFlow = state.backend === "physical_setup" || state.backend === "physical";
    ["global", "wrist"].forEach((cameraRole) => {
      el(`${cameraRole}-camera-controls`).hidden = !isPhysicalFlow;
    });
    if (!isPhysicalFlow) return;
    const resolutionOptions = state.camera_resolution_options || [];
    const signature = JSON.stringify([catalog, resolutionOptions]);
    const selection = state.camera_selection || {};
    const resolutionSelection = state.camera_resolution_selection || {};
    const connecting = Boolean(state.camera_setup_connecting);
    if (signature !== cameraCatalogSignature) {
      cameraCatalogSignature = signature;
      ["global", "wrist"].forEach((cameraRole) => {
        const select = el(`${cameraRole}-camera-select`);
        select.replaceChildren();
        catalog.forEach((camera) => {
          const option = document.createElement("option");
          option.value = camera.key;
          option.textContent = `[${camera.index}] ${camera.name} (${camera.profile})`;
          select.appendChild(option);
        });
        const resolutionSelect = el(`${cameraRole}-resolution-select`);
        resolutionSelect.replaceChildren();
        resolutionOptions.forEach((resolution) => {
          const option = document.createElement("option");
          option.value = resolution.key;
          option.textContent = resolution.label;
          resolutionSelect.appendChild(option);
        });
      });
      if (selection.global && [...el("global-camera-select").options].some((option) => option.value === selection.global)) {
        el("global-camera-select").value = selection.global;
      }
      if (selection.wrist && [...el("wrist-camera-select").options].some((option) => option.value === selection.wrist)) {
        el("wrist-camera-select").value = selection.wrist;
      }
      if (resolutionSelection.global && [...el("global-resolution-select").options].some((option) => option.value === resolutionSelection.global)) {
        el("global-resolution-select").value = resolutionSelection.global;
      }
      if (resolutionSelection.wrist && [...el("wrist-resolution-select").options].some((option) => option.value === resolutionSelection.wrist)) {
        el("wrist-resolution-select").value = resolutionSelection.wrist;
      }
      cameraSelectionDirty.clear();
    }
    ["global", "wrist"].forEach((cameraRole) => {
      const sourceSelect = el(`${cameraRole}-camera-select`);
      const resolutionSelect = el(`${cameraRole}-resolution-select`);
      const serverMatchesDraft = selection[cameraRole] === sourceSelect.value
        && resolutionSelection[cameraRole] === resolutionSelect.value;
      if (cameraSelectionDirty.has(cameraRole) && serverMatchesDraft && state.backend === "physical") {
        cameraSelectionDirty.delete(cameraRole);
      }
      if (!cameraSelectionDirty.has(cameraRole) && !connecting) {
        if (selection[cameraRole]) sourceSelect.value = selection[cameraRole];
        if (resolutionSelection[cameraRole]) resolutionSelect.value = resolutionSelection[cameraRole];
      }
      sourceSelect.disabled = connecting;
      resolutionSelect.disabled = connecting;
      const apply = el(`${cameraRole}-camera-apply`);
      apply.disabled = connecting || role !== "control" || catalog.length < 2;
      apply.textContent = state.backend === "physical"
        ? `Apply ${cameraRole} only`
        : "Connect both cameras";
    });
  }

  function assignedCamera(state, cameraRole) {
    const explicit = state.camera_assignments?.[cameraRole];
    if (explicit) return explicit;
    const key = state.camera_selection?.[cameraRole];
    return (state.camera_catalog || []).find((camera) => camera.key === key) || null;
  }

  function cameraLabel(camera) {
    if (!camera) return "Unassigned";
    const resolution = camera.width && camera.height
      ? `${camera.width}x${camera.height}`
      : camera.resolution === "native"
        ? "native"
        : "resolution unknown";
    return `[${camera.index}] ${camera.name} · ${resolution}`;
  }

  function setToggleCard(id, on, disabled = false) {
    const card = el(id);
    card.classList.toggle("latched", on);
    card.classList.toggle("toggle-on", on);
    card.classList.toggle("disabled-control", disabled);
    card.setAttribute("aria-disabled", disabled ? "true" : "false");
    card.setAttribute("aria-pressed", on ? "true" : "false");
    card.querySelector("b").textContent = on ? "ON" : "OFF";
  }

  function rawMetric(label, value, suffix = "") {
    if (value == null) return "";
    return `<span><small>${label}</small><b>${Number(value).toFixed(1)}${suffix}</b></span>`;
  }

  function textMetric(label, value) {
    if (value == null) return "";
    return `<span><small>${label}</small><b>${value}</b></span>`;
  }

  function wristViewTarget(state, code) {
    const key = wristViewTargetKeys[code];
    const target = key == null ? null : state?.wrist_roll_camera_targets_deg?.[key];
    const limits = state?.wrist_roll_limits_deg;
    if (target == null) return null;
    const numericTarget = Number(target);
    const valid = Array.isArray(limits) && limits.length === 2
      ? numericTarget >= Number(limits[0]) && numericTarget <= Number(limits[1])
      : true;
    return { target: numericTarget, valid };
  }

  function formatWristView(state, code, label) {
    const view = wristViewTarget(state, code);
    if (view == null) return `${label} —`;
    return `${label} ${view.target.toFixed(1)}°${view.valid ? "" : " unavailable"}`;
  }

  const SVG_NS = "http://www.w3.org/2000/svg";

  function svgNode(name, attributes = {}) {
    const node = document.createElementNS(SVG_NS, name);
    Object.entries(attributes).forEach(([key, value]) => node.setAttribute(key, String(value)));
    return node;
  }

  function projectPosePoint(point) {
    const [x, y, z] = point.map(Number);
    const cy = Math.cos(poseView.yaw);
    const sy = Math.sin(poseView.yaw);
    const cp = Math.cos(poseView.pitch);
    const sp = Math.sin(poseView.pitch);
    const horizontal = cy * x - sy * y;
    const depth = sy * x + cy * y;
    const vertical = cp * z - sp * depth;
    const scale = 690 * poseView.zoom;
    return { x: 180 + horizontal * scale, y: 250 - vertical * scale, depth };
  }

  function poseLine(svg, start, end, attributes = {}) {
    const a = projectPosePoint(start);
    const b = projectPosePoint(end);
    svg.appendChild(svgNode("line", { x1: a.x, y1: a.y, x2: b.x, y2: b.y, ...attributes }));
  }

  function drawPoseGrid(svg) {
    for (let step = -2; step <= 2; step += 1) {
      const offset = step * 0.08;
      poseLine(svg, [-0.18, offset, 0], [0.18, offset, 0], { stroke: "#26323b", "stroke-width": 1 });
      poseLine(svg, [offset, -0.18, 0], [offset, 0.18, 0], { stroke: "#26323b", "stroke-width": 1 });
    }
    const axes = [
      [[0, 0, 0], [0.09, 0, 0], "#f06f6f", "X"],
      [[0, 0, 0], [0, 0.09, 0], "#76c982", "Y"],
      [[0, 0, 0], [0, 0, 0.09], "#6ea5ff", "Z"],
    ];
    axes.forEach(([start, end, color, label]) => {
      poseLine(svg, start, end, { stroke: color, "stroke-width": 2, opacity: .8 });
      const projected = projectPosePoint(end);
      const text = svgNode("text", { x: projected.x + 4, y: projected.y - 3, fill: color, "font-size": 9, "font-weight": 700 });
      text.textContent = label;
      svg.appendChild(text);
    });
  }

  function drawSkeleton(svg, skeleton, options) {
    if (!skeleton?.points || !skeleton?.segments) return;
    const actualJoints = new Set(Object.values(skeleton.joint_points || {}));
    const helperPoints = new Set(skeleton.helper_points || []);
    const segments = [...skeleton.segments].sort((left, right) => {
      const leftDepth = (projectPosePoint(skeleton.points[left[0]]).depth + projectPosePoint(skeleton.points[left[1]]).depth) / 2;
      const rightDepth = (projectPosePoint(skeleton.points[right[0]]).depth + projectPosePoint(skeleton.points[right[1]]).depth) / 2;
      return leftDepth - rightDepth;
    });
    segments.forEach(([first, second]) => {
      poseLine(svg, skeleton.points[first], skeleton.points[second], {
        stroke: options.color,
        "stroke-width": first.includes("jaw") || second.includes("jaw") ? options.width - 1 : options.width,
        "stroke-linecap": "round",
        "stroke-dasharray": options.dash || "",
        opacity: options.opacity,
      });
    });
    Object.entries(skeleton.points).forEach(([name, point]) => {
      const isActuated = actualJoints.has(name);
      if (!isActuated && !helperPoints.has(name)) return;
      const projected = projectPosePoint(point);
      svg.appendChild(svgNode("circle", {
        cx: projected.x,
        cy: projected.y,
        r: isActuated
          ? (name === "gripper_hinge" ? options.radius - 1 : options.radius)
          : Math.max(1.5, options.radius * .45),
        fill: isActuated ? options.color : "#111a20",
        stroke: options.color,
        "stroke-width": isActuated ? 1 : .75,
        opacity: isActuated ? options.opacity : options.opacity * .45,
      }));
    });
  }

  function renderPoseAlignment(state) {
    const alignment = state.pose_alignment || {};
    const svg = el("pose-svg");
    svg.replaceChildren();
    const definitions = svgNode("defs");
    const arrowhead = svgNode("marker", {
      id: "pose-arrowhead",
      markerWidth: 7,
      markerHeight: 7,
      refX: 6,
      refY: 3.5,
      orient: "auto",
      markerUnits: "strokeWidth",
    });
    arrowhead.appendChild(svgNode("path", { d: "M0,0 L7,3.5 L0,7 Z", fill: "context-stroke" }));
    definitions.appendChild(arrowhead);
    svg.appendChild(definitions);
    drawPoseGrid(svg);
    const follower = alignment.follower;
    const leader = alignment.leader;
    const worstJoint = alignment.worst_joint;
    if (leader) drawSkeleton(svg, leader, { color: "#f2a65a", width: 7, radius: 5, dash: "8 5", opacity: .7 });
    if (follower) drawSkeleton(svg, follower, { color: "#62e0b8", width: 4, radius: 4, opacity: .95 });
    if (leader && follower && alignment.status !== "keyboard_attached") {
      const vectorPoints = follower.vector_points || follower.joint_points || {};
      Object.entries(vectorPoints).forEach(([joint, pointName]) => {
        const from = leader.points?.[pointName];
        const to = follower.points?.[pointName];
        if (!from || !to) return;
        poseLine(svg, from, to, {
          stroke: joint === worstJoint ? "#ff776d" : "#82aaff",
          "stroke-width": joint === worstJoint ? 2.5 : 1.5,
          "marker-end": "url(#pose-arrowhead)",
          opacity: joint === worstJoint ? .95 : .72,
        });
      });
    }

    const status = alignment.status || "render_unavailable";
    const modeNames = {
      keyboard_attached: "Keyboard mode · poses attached",
      awaiting_leader_sample: "Waiting for leader sample",
      pickup_required: "Leader pickup required",
      gripper_pickup_required: "Gripper pickup required",
      following: "Leader following",
      hardware_not_connected: "Hardware not connected",
      render_unavailable: "Pose view unavailable",
    };
    el("pose-mode").textContent = modeNames[status] || status.replaceAll("_", " ");
    const guidance = el("pose-guidance");
    guidance.className = "pose-guidance";
    if (status === "pickup_required" || status === "gripper_pickup_required") {
      const correction = Number(alignment.leader_correction || 0);
      const unit = worstJoint === "gripper" ? " units" : "°";
      guidance.textContent = `Move leader ${alignment.worst_joint_display || worstJoint} ${correction >= 0 ? "+" : ""}${correction.toFixed(1)}${unit}`;
      guidance.classList.add("align");
    } else if (status === "following") {
      guidance.textContent = "Pickup complete · follower is tracking the leader";
      guidance.classList.add("ready");
    } else if (status === "keyboard_attached") {
      guidance.textContent = "Keyboard control · leader overlay attached to follower";
      guidance.classList.add("ready");
    } else if (status === "awaiting_leader_sample") {
      guidance.textContent = "Move the leader slightly to acquire its live pose.";
      guidance.classList.add("align");
    } else {
      guidance.textContent = alignment.message || "Connect both arms to show alignment.";
      guidance.classList.add("unavailable");
    }
    const armTolerance = alignment.arm_tolerance_deg;
    const jawTolerance = alignment.gripper_tolerance_units;
    el("pose-tolerance").textContent = armTolerance == null
      ? "—"
      : `Pickup tolerance: ±${Number(armTolerance).toFixed(1)}° joints · ±${Number(jawTolerance).toFixed(1)} jaw units`;
    const moveToLeader = el("move-to-leader");
    moveToLeader.hidden = false;
    moveToLeader.disabled = state.backend !== "physical"
      || role !== "control"
      || !state.armed
      || !state.input_fresh
      || state.control_source !== "leader"
      || !state.leader_pose
      || !state.leader_pose_fresh
      || state.leader_resume_requires_reselect
      || Boolean(state.active_transition);
    moveToLeader.title = state.backend !== "physical"
      ? "A live physical leader pose is required"
      : state.control_source !== "leader"
        ? "Switch to leader control first"
        : state.leader_resume_requires_reselect
          ? "Reselect leader control and complete pickup before moving"
        : !state.leader_pose_fresh
          ? "Waiting for a currently fresh leader sample"
        : !state.leader_pose
          ? "Waiting for a leader pose sample"
          : state.active_transition
            ? `Wait for the ${state.active_transition} transition to finish`
            : "Preflight and move the follower to the currently sampled leader pose";
  }

  function render(state) {
    const physical = state.backend === "physical";
    const physicalSetup = state.backend === "physical_setup";
    const mode = state.orientation_mode || "";
    const downLocked = mode === "straight_down_locked";
    const cameraLocked = mode === "camera_plane_locked";
    const orientationLocked = downLocked || cameraLocked;
    const positionOnly = mode === "position_only";
    const orientationIndependent = mode === "elevation_roll";
    const transitionActive = Boolean(state.active_transition);
    const recovery = state.camera_boundary_recovery || {};
    const motionHold = state.motion_hold || {};
    const motionHeld = Boolean(motionHold.active || recovery.active);
    const recoverButton = el("recover-camera-boundary");
    recoverButton.hidden = !physical || !(recovery.needed || recovery.active);
    recoverButton.disabled = role !== "control" || !state.armed || !state.input_fresh
      || Boolean(recovery.active) || Boolean(state.physical_replay_active)
      || Object.keys(state.camera_errors || {}).length > 0;
    recoverButton.textContent = recovery.active ? "Recovering camera clearance…" : "Recover camera clearance";
    recoverButton.title = "Slow wrist-only exit from a nearby recorded clearance boundary; other joints stay fixed";
    const resumeButton = el("resume-motion");
    resumeButton.hidden = !physical || !motionHold.active;
    resumeButton.disabled = role !== "control" || !state.input_fresh || !motionHold.resume_allowed;
    el("backend-label").textContent = `SO-101 / ${state.backend}`;
    const torqueLabel = physical || physicalSetup ? "Torque" : "Simulation";
    el("arm").textContent = `${torqueLabel} ${state.armed ? "enabled" : "disabled"} · Enter`;
    el("arm").classList.toggle("toggle-on", Boolean(state.armed));
    el("arm").setAttribute("aria-pressed", state.armed ? "true" : "false");
    el("arm").disabled = role !== "control" || physicalSetup || (!state.armed && !state.input_fresh);
    el("arm").title = !state.input_fresh
      ? "Focus this dashboard tab and wait for Input fresh"
      : role !== "control"
        ? "Use Take control in this tab first"
        : state.armed ? "Disable torque" : "Enable follower torque";
    const leaderSelected = state.control_source === "leader";
    const sourceButton = el("control-source");
    sourceButton.hidden = false;
    sourceButton.textContent = `${leaderSelected ? "Leader" : "Keyboard"} control · P`;
    sourceButton.classList.toggle("toggle-on", leaderSelected);
    sourceButton.setAttribute("aria-pressed", leaderSelected ? "true" : "false");
    sourceButton.disabled = !physical || role !== "control" || !state.armed || !state.input_fresh || transitionActive || (!leaderSelected && !state.leader_available);
    sourceButton.title = !physical
      ? "Leader control is available only with the physical follower"
      : transitionActive
        ? `Wait for the ${state.active_transition} transition to finish`
      : state.leader_available
      ? (state.leader_resume_requires_reselect
        ? "Remote input recovered; switch to keyboard and back before pickup"
        : state.leader_pickup_required ? "Leader selected; match it to the follower before pickup" : "Switch without moving or resetting the follower")
      : (state.leader_error || "Restart with --leader-port to enable leader control");
    const clutchButton = el("gripper-clutch");
    clutchButton.hidden = false;
    clutchButton.textContent = `${state.gripper_clutch_frozen ? "Gripper frozen" : state.gripper_pickup_required ? "Gripper pickup" : "Gripper follows"} · O`;
    clutchButton.classList.toggle("toggle-on", Boolean(state.gripper_clutch_frozen));
    clutchButton.setAttribute("aria-pressed", state.gripper_clutch_frozen ? "true" : "false");
    clutchButton.disabled = !physical || role !== "control" || !state.armed || !state.input_fresh || transitionActive || !leaderSelected;
    clutchButton.title = !physical
      ? "Gripper clutch is available only with physical leader control"
      : !leaderSelected
        ? "Switch to leader control first"
      : transitionActive
        ? `Wait for the ${state.active_transition} transition to finish`
      : state.gripper_pickup_required
      ? "Match the leader jaw to the follower jaw to resume gripper following"
      : "Freeze or resume only the gripper while arm joints continue following";
    const presetNames = state.preset_names || [];
    for (const [buttonId, presetName] of [["move-home", "home"], ["move-partial-home", "home"], ["move-fold", "fold"]]) {
      const button = el(buttonId);
      const available = presetNames.includes(presetName);
      button.hidden = false;
      button.disabled = !physical || role !== "control" || !state.input_fresh || !state.armed || transitionActive || motionHeld || orientationLocked || !available;
      button.title = !physical
        ? "Physical pose presets are unavailable in simulation"
        : !available
        ? `${presetName} preset is unavailable`
        : !state.armed
          ? "Enable torque first"
          : orientationLocked
            ? "Release the active orientation lock first"
          : transitionActive
            ? `The ${state.active_transition} transition is still running`
            : state.preset_notes?.[presetName] || `Move to ${presetName}`;
    }
    el("armed").textContent = state.armed ? (physical ? "ARMED PHYSICAL" : "ARMED SIM") : "Disarmed";
    el("armed").className = state.armed ? "good" : "";
    const statusControlSource = el("status-control-source");
    statusControlSource.textContent = physical ? (leaderSelected ? "Leader" : "Keyboard") : physicalSetup ? "Unavailable" : "Keyboard";
    statusControlSource.className = leaderSelected ? "leader-source" : "";
    const remoteStatus = el("remote-leader-status");
    const remotePolling = state.leader_polling?.transport === "udp-hmac-v1"
      ? state.leader_polling
      : null;
    remoteStatus.hidden = !remotePolling;
    if (remotePolling) {
      const age = remotePolling.sample_age_ms == null ? "no sample" : `${Number(remotePolling.sample_age_ms).toFixed(0)} ms`;
      remoteStatus.querySelector("b").textContent = `${age} · ${Number(remotePolling.actual_hz || 0).toFixed(1)} Hz · gaps ${remotePolling.sequence_gaps || 0} · reorder ${remotePolling.reordered || 0} · reject ${remotePolling.rejected || 0}`;
    }
    el("heartbeat").textContent = state.input_fresh ? "Input fresh" : "Input stale";
    el("heartbeat").className = state.input_fresh ? "pill good" : "pill warn";
    const decision = state.last_decision;
    el("decision").textContent = decision ? `${decision.reason_code}: ${decision.message}` : "No command yet.";
    const xyz = state.measured_xyz_m?.map((value) => value * 1000) || null;
    el("control-x").textContent = xyz ? `${xyz[0].toFixed(1)} mm` : "—";
    el("control-y").textContent = xyz ? `${xyz[1].toFixed(1)} mm` : "—";
    el("control-z").textContent = xyz ? `${xyz[2].toFixed(1)} mm` : "—";
    el("control-elevation").textContent = state.elevation_deg == null ? "—" : `${state.elevation_deg.toFixed(1)}°`;
    const measuredWristRoll = state.measured_joints?.wrist_roll;
    el("control-roll").textContent = measuredWristRoll == null ? "—" : `${Number(measuredWristRoll).toFixed(1)}°`;
    const gripperRoll = state.tool_roll_deg == null ? "—" : `${Number(state.tool_roll_deg).toFixed(1)}°`;
    el("roll-jog-hint").textContent = "S / G · wrist roll + / −";
    el("roll-view-hint").textContent = [
      formatWristView(state, "KeyR", "R"),
      formatWristView(state, "KeyE", "E"),
      formatWristView(state, "KeyT", "T"),
    ].join(" · ");
    el("control-jaw").textContent = state.jaw_position == null ? "—" : `${state.jaw_position.toFixed(2)} units`;
    const selectedSpeedLevel = speedProfileLevels[state.profile] || 3;
    const displayedSpeedLevel = state.profile_boosted ? 5 : selectedSpeedLevel;
    const speedStatusText = state.profile_boosted
      ? "5 / 5 · temporary maximum"
      : `${selectedSpeedLevel} / 5 · ${state.profile || "coarse"}`;
    el("control-speed").querySelector("b").textContent = speedStatusText;
    el("control-speed-status").textContent = speedStatusText;
    const speedSlider = el("speed-slider");
    speedSlider.value = String(displayedSpeedLevel);
    speedSlider.disabled = role !== "control" || !state.input_fresh || physicalSetup || leaderSelected || transitionActive;
    speedSlider.title = leaderSelected
      ? "Switch to keyboard control to select its jog speed"
      : transitionActive
        ? `Wait for the ${state.active_transition} transition to finish`
        : "Select keyboard jog speed level 1 through 5";
    document.querySelectorAll(".jog-button").forEach((button) => {
      const orientationJog = button.dataset.jogKind === "orientation";
      button.disabled = role !== "control"
        || !state.input_fresh
        || !state.armed
        || physicalSetup
        || leaderSelected
        || transitionActive
        || motionHeld
        || (orientationJog && !orientationIndependent);
      if (button.disabled) releaseJogButton(button);
      button.title = leaderSelected
        ? "Switch to keyboard control first"
        : transitionActive
          ? `Wait for the ${state.active_transition} transition to finish`
          : orientationJog && !orientationIndependent
            ? "Enable independent orientation control first"
            : `Hold to actuate ${button.getAttribute("aria-label").toLowerCase()}`;
    });
    const activeKeys = state.active_keys || [];
    document.querySelectorAll("kbd[data-codes]").forEach((node) => {
      const codes = (node.dataset.codes || "").split(" ").filter(Boolean);
      node.classList.toggle("active", codes.some((code) => activeKeys.includes(code)));
    });
    el("control-elevation-card").classList.toggle("disabled-control", !orientationIndependent);
    el("control-roll-card").classList.toggle("disabled-control", orientationLocked);
    el("control-roll-card").setAttribute("aria-disabled", orientationLocked ? "true" : "false");
    el("roll-jog-hint").classList.toggle("disabled-hint", !orientationIndependent);
    const positionToggleDisabled = role !== "control"
      || !state.input_fresh
      || !state.armed
      || physicalSetup
      || leaderSelected
      || transitionActive
      || motionHeld
      || orientationLocked;
    setToggleCard("toggle-position", positionOnly, positionToggleDisabled);
    el("toggle-position").disabled = positionToggleDisabled;
    el("toggle-position").title = leaderSelected
      ? "Switch to keyboard control before changing IK orientation mode"
      : orientationLocked
        ? "Release the active orientation lock first"
        : transitionActive
          ? `Wait for the ${state.active_transition} transition to finish`
          : "Toggle between position-only IK and independent elevation/wrist-roll control";
    renderPoseAlignment(state);
    if (motionHeld) {
      for (const id of ["control-source", "gripper-clutch", "speed-slider", "move-to-leader"]) {
        el(id).disabled = true;
      }
    }
    const strip = el("health-strip");
    strip.replaceChildren();
    Object.entries(state.servo_health || {}).forEach(([jointName, health]) => {
      const card = document.createElement("article");
      const metrics = [
        rawMetric("Position", health.position, jointName === "gripper" ? " units" : "°"),
        textMetric("Torque", health.torque_enabled == null ? null : (Number(health.torque_enabled) ? "ON" : "OFF")),
        rawMetric("Temp", health.temperature_c, " °C"),
        rawMetric("Voltage", health.voltage_raw == null ? null : Number(health.voltage_raw) * 0.1, " V"),
        rawMetric("Current", health.current_raw == null ? null : Number(health.current_raw) * 6.5, " mA"),
      ].filter(Boolean).join("");
      const rawOnly = health.state === "UNKNOWN" && metrics;
      const effectiveState = rawOnly ? "NORMAL" : health.state;
      card.className = `actuator-card health-${String(effectiveState).toLowerCase()}`;
      const stateLabel = effectiveState === "NORMAL" ? "CONNECTED" : effectiveState;
      const healthMessage = rawOnly
        ? "Live raw telemetry; no active servo protection fault"
        : health.message || "No warning";
      card.innerHTML = `<div><h3>${health.display_name}</h3><strong>${stateLabel}</strong></div>`
        + `<div class="actuator-metrics">${metrics || "<em>Telemetry unavailable</em>"}</div>`
        + `<p>${healthMessage}</p>`;
      strip.appendChild(card);
    });
    const workflow = state.workflow || {};
    el("critical-count").textContent = workflow.critical_point_count ?? 0;
    el("candidate-count").textContent = workflow.candidate_count ?? 0;
    el("selected-candidate").textContent = workflow.selected_candidate_id || "—";
    el("workflow-status").textContent = workflow.status_message || "Not recording";
    updateCameraSetup(state);
    if (physical) {
      el("primary-camera-title").textContent = "Global camera";
      const roles = state.camera_roles || [];
      const globalCamera = assignedCamera(state, "global");
      const wristCamera = assignedCamera(state, "wrist");
      const cameraErrors = state.camera_errors || {};
      el("primary-camera-note").textContent = cameraErrors.global
        ? `${cameraLabel(globalCamera)} · camera issue: ${cameraErrors.global}`
        : roles.includes("global")
          ? cameraLabel(globalCamera)
          : "Global feed unavailable — choose another source";
      el("wrist-camera-note").textContent = cameraErrors.wrist
        ? `${cameraLabel(wristCamera)} · camera issue: ${cameraErrors.wrist}`
        : roles.includes("wrist")
          ? cameraLabel(wristCamera)
          : "Wrist feed unavailable — choose another source";
      el("sim-frame").alt = `Global camera: ${cameraLabel(globalCamera)}`;
      el("wrist-frame").alt = `Wrist camera: ${cameraLabel(wristCamera)}`;
    } else if (physicalSetup) {
      el("primary-camera-title").textContent = "Global camera";
      el("primary-camera-note").textContent = "Select this panel's source and resolution";
      el("wrist-camera-note").textContent = "Select this panel's source and resolution";
    } else {
      el("primary-camera-title").textContent = "MuJoCo model viewport";
      el("primary-camera-note").textContent = "Not a calibrated task camera";
      el("wrist-camera-note").textContent = "Physical mode only";
    }
    const selected = workflow.selected_candidate_id;
    el("replay-physical").disabled = !physical || role !== "control" || !selected || !(state.simulation_passed_candidates || []).includes(selected) || state.physical_replay_active;
  }

  function clearKeys() {
    held.clear();
    document.querySelectorAll(".jog-button.active").forEach((button) => button.classList.remove("active"));
    sequenced("key_state_snapshot", { pressed_codes: [] });
  }

  const sendActiveHeartbeat = () => {
    const visible = !document.hidden;
    sequenced("heartbeat", { focus: visible, visible });
  };

  keyboardPanel.addEventListener("pointerdown", () => {
    if (role !== "control") sequenced("take_control");
    keyboardPanel.focus({ preventScroll: true });
    sendActiveHeartbeat();
  });

  el("speed-slider").addEventListener("input", (event) => {
    if (event.currentTarget.disabled || role !== "control") return;
    const level = Math.max(1, Math.min(5, Number(event.currentTarget.value) || 3));
    sendActiveHeartbeat();
    sequenced("key_down", { code: `Digit${level}` });
    sequenced("key_up", { code: `Digit${level}` });
  });

  const releaseJogButton = (button) => {
    const code = button.dataset.jogCode;
    if (!held.has(code)) return;
    held.delete(code);
    button.classList.remove("active");
    sequenced("key_up", { code });
    sendActiveHeartbeat();
  };
  document.querySelectorAll(".jog-button").forEach((button) => {
    button.addEventListener("pointerdown", (event) => {
      if (button.disabled || role !== "control") return;
      event.preventDefault();
      const code = button.dataset.jogCode;
      button.setPointerCapture(event.pointerId);
      button.classList.add("active");
      held.add(code);
      sendActiveHeartbeat();
      sequenced("key_down", { code });
    });
    button.addEventListener("pointerup", () => releaseJogButton(button));
    button.addEventListener("pointercancel", () => releaseJogButton(button));
    button.addEventListener("lostpointercapture", () => releaseJogButton(button));
    button.addEventListener("contextmenu", (event) => event.preventDefault());
  });

  window.addEventListener("keydown", (event) => {
    if (event.target === el("speed-slider") && (event.code === "ArrowLeft" || event.code === "ArrowRight")) return;
    if (event.repeat || !controlledCodes.includes(event.code)) return;
    if (role !== "control") {
      event.preventDefault();
      sequenced("take_control");
      el("decision").textContent = "INPUT_LEASE: control requested for this tab; press the key again";
      return;
    }
    event.preventDefault();
    const requestedWristView = wristViewTarget(latest, event.code);
    if (requestedWristView && !requestedWristView.valid) {
      const limits = latest.wrist_roll_limits_deg;
      el("decision").textContent = `JOINT_LIMIT: ${event.key || event.code} target ${requestedWristView.target.toFixed(1)}° is outside wrist-roll range [${Number(limits[0]).toFixed(1)}°, ${Number(limits[1]).toFixed(1)}°]`;
      return;
    }
    sendActiveHeartbeat();
    let directPresetRequest = false;
    if (latest?.backend === "physical") {
      const oneClickTransition = {
        KeyR: "wrist_roll_reference_minus_90",
        KeyE: "wrist_roll_reference_plus_90",
        KeyT: "wrist_roll_reference",
      }[event.code];
      if (event.code === "Space" || event.code === "KeyN") {
        const homeEvent = event.code === "KeyN"
          ? "request_home"
          : latest.control_source === "leader"
            ? "request_leader_pose"
            : "request_home_preserve_wrist";
        sequenced("request_transition", { event: homeEvent, confirmed: true });
        directPresetRequest = true;
      } else if (event.code === "KeyM") {
        sequenced("request_transition", { event: "request_fold", confirmed: true });
        directPresetRequest = true;
      } else if (oneClickTransition) {
        sequenced("authorize_transition", { event: oneClickTransition, confirmed: true });
      }
    }
    if (event.code === "Enter") {
      clearKeys();
      sequenced(latest?.armed ? "disarm" : "arm", { confirmed: true });
      directPresetRequest = true;
    }
    if (event.code === "KeyX") {
      sequenced("marker_options", {
        semantic_kind: el("marker-kind").value,
        exactness: el("marker-exactness").value,
      });
    }
    if (!directPresetRequest) {
      held.add(event.code);
      sequenced("key_down", { code: event.code });
    }
  }, { capture: true });
  window.addEventListener("keyup", (event) => {
    if (role !== "control" || !held.has(event.code)) return;
    event.preventDefault();
    held.delete(event.code);
    sequenced("key_up", { code: event.code });
    sendActiveHeartbeat();
  }, { capture: true });
  window.addEventListener("blur", clearKeys);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) clearKeys();
    else sendActiveHeartbeat();
  });

  el("arm").addEventListener("click", () => {
    clearKeys();
    sequenced(latest?.armed ? "disarm" : "arm", { confirmed: true });
  });
  el("control-source").addEventListener("click", () => {
    clearKeys();
    sequenced("toggle_control_source");
  });
  el("gripper-clutch").addEventListener("click", () => {
    clearKeys();
    sequenced("toggle_gripper_clutch");
  });
  el("toggle-position").addEventListener("click", () => {
    clearKeys();
    sendActiveHeartbeat();
    sequenced("key_down", { code: "Tab" });
    sequenced("key_up", { code: "Tab" });
  });
  const poseStage = el("pose-stage");
  poseStage.addEventListener("pointerdown", (event) => {
    if (event.target.closest("button")) return;
    poseDrag = { x: event.clientX, y: event.clientY };
    poseStage.classList.add("dragging");
    poseStage.setPointerCapture(event.pointerId);
  });
  poseStage.addEventListener("pointermove", (event) => {
    if (!poseDrag) return;
    poseView.yaw += (event.clientX - poseDrag.x) * 0.012;
    poseView.pitch = Math.max(-1.25, Math.min(1.25, poseView.pitch + (event.clientY - poseDrag.y) * 0.009));
    poseDrag = { x: event.clientX, y: event.clientY };
    if (latest) renderPoseAlignment(latest);
  });
  const finishPoseDrag = (event) => {
    poseDrag = null;
    poseStage.classList.remove("dragging");
    if (event?.pointerId != null && poseStage.hasPointerCapture(event.pointerId)) poseStage.releasePointerCapture(event.pointerId);
  };
  poseStage.addEventListener("pointerup", finishPoseDrag);
  poseStage.addEventListener("pointercancel", finishPoseDrag);
  poseStage.addEventListener("wheel", (event) => {
    event.preventDefault();
    poseView.zoom = Math.max(.55, Math.min(2.2, poseView.zoom * Math.exp(-event.deltaY * .0012)));
    if (latest) renderPoseAlignment(latest);
  }, { passive: false });
  const resetPoseView = () => {
    poseView.yaw = -0.68;
    poseView.pitch = 0.42;
    poseView.zoom = 1.0;
    if (latest) renderPoseAlignment(latest);
  };
  poseStage.addEventListener("dblclick", resetPoseView);
  el("pose-reset").addEventListener("click", resetPoseView);
  el("take-control").addEventListener("click", () => {
    held.clear();
    sequenced("take_control");
  });
  el("move-home").addEventListener("click", () => {
    clearKeys();
    sequenced("request_transition", { event: "request_home", confirmed: true });
  });
  el("recover-camera-boundary").addEventListener("click", () => {
    clearKeys();
    sequenced("recover_camera_boundary", { confirmed: true });
  });
  el("resume-motion").addEventListener("click", () => {
    clearKeys();
    sequenced("resume_motion", { confirmed: true });
  });
  el("move-partial-home").addEventListener("click", () => {
    clearKeys();
    sequenced("request_transition", { event: "request_home_preserve_wrist", confirmed: true });
  });
  el("move-fold").addEventListener("click", () => {
    clearKeys();
    sequenced("request_transition", { event: "request_fold", confirmed: true });
  });
  el("move-to-leader").addEventListener("click", () => {
    clearKeys();
    sequenced("request_transition", { event: "request_leader_pose", confirmed: true });
  });
  function applyCamera(cameraRole) {
    const globalCameraKey = el("global-camera-select").value;
    const wristCameraKey = el("wrist-camera-select").value;
    const globalCameraResolution = el("global-resolution-select").value;
    const wristCameraResolution = el("wrist-resolution-select").value;
    if (!globalCameraKey || !wristCameraKey) return;
    if (globalCameraKey === wristCameraKey) {
      window.alert("Choose two different camera sources.");
      return;
    }
    if (latest?.backend === "physical") {
      sequenced("reconfigure_camera", {
        role: cameraRole,
        camera_key: cameraRole === "global" ? globalCameraKey : wristCameraKey,
        camera_resolution: cameraRole === "global" ? globalCameraResolution : wristCameraResolution,
      });
      return;
    }
    sequenced("connect_hardware", {
      global_camera_key: globalCameraKey,
      wrist_camera_key: wristCameraKey,
      global_camera_resolution: globalCameraResolution,
      wrist_camera_resolution: wristCameraResolution,
    });
  }
  el("global-camera-apply").addEventListener("click", () => applyCamera("global"));
  el("wrist-camera-apply").addEventListener("click", () => applyCamera("wrist"));
  el("global-camera-select").addEventListener("change", () => {
    cameraSelectionDirty.add("global");
  });
  el("wrist-camera-select").addEventListener("change", () => {
    cameraSelectionDirty.add("wrist");
  });
  el("global-resolution-select").addEventListener("change", () => {
    cameraSelectionDirty.add("global");
  });
  el("wrist-resolution-select").addEventListener("change", () => {
    cameraSelectionDirty.add("wrist");
  });
  el("replay-physical").addEventListener("click", () => {
    const candidate = latest?.workflow?.selected_candidate_id;
    if (!candidate) return;
    const expected = `REPLAY ${candidate}`;
    const confirmation = window.prompt(`Clear the workspace and keep access to power. Type ${expected} to execute this one candidate:`) || "";
    sequenced("replay_physical", { candidate_id: candidate, confirmation });
  });

  setInterval(() => {
    if (role !== "control") return;
    // Embedded browser surfaces can report their focus state as false even
    // while they deliver real key events. The visible control lease is the
    // reliable input gate; hidden tabs still stop immediately.
    const visible = !document.hidden;
    sequenced("heartbeat", { focus: visible, visible });
    sequenced("key_state_snapshot", { pressed_codes: [...held] });
  }, 100);
  setInterval(() => {
    if (!authenticated || !latest) return;
    const stamp = Date.now();
    if (latest.backend === "physical") {
      const roles = latest.camera_roles || [];
      const globalCamera = assignedCamera(latest, "global");
      const wristCamera = assignedCamera(latest, "wrist");
      const globalImage = el("sim-frame");
      const wristImage = el("wrist-frame");
      globalImage.hidden = !roles.includes("global");
      wristImage.hidden = !roles.includes("wrist");
      if (roles.includes("global")) globalImage.src = `/camera-frame/global.jpg?t=${stamp}&source=${encodeURIComponent(globalCamera?.key || "")}`;
      if (roles.includes("wrist")) wristImage.src = `/camera-frame/wrist.jpg?t=${stamp}&source=${encodeURIComponent(wristCamera?.key || "")}`;
    } else if (latest.backend === "simulation") {
      el("sim-frame").hidden = false;
      el("sim-frame").src = `/sim-frame.jpg?t=${stamp}`;
      el("wrist-frame").hidden = true;
    } else {
      el("sim-frame").hidden = true;
      el("wrist-frame").hidden = true;
    }
  }, 120);
})();
