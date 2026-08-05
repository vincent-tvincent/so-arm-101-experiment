(() => {
  const protocol = window.location.protocol === "https:" ? "wss" : "ws";
  const socket = new WebSocket(`${protocol}://${window.location.host}/ws`);
  const held = new Set();
  let sequence = 0;
  let role = "observer";
  let authenticated = false;
  let latest = null;
  let cameraCatalogSignature = "";
  const cameraSelectionDirty = new Set();

  const el = (id) => document.getElementById(id);
  const keyboardPanel = el("keyboard-control-panel");
  const send = (payload) => {
    if (socket.readyState === WebSocket.OPEN) {
      socket.send(JSON.stringify(payload));
    }
  };
  const sequenced = (type, extra = {}) => send({ type, sequence: sequence++, ...extra });

  socket.addEventListener("message", (event) => {
    const message = JSON.parse(event.data);
    if (message.type === "client_role") {
      authenticated = true;
      role = message.role;
      el("role").textContent = role === "control" ? "Control lease" : "Observer only";
      el("take-control").hidden = role === "control";
      el("arm").disabled = true;
      if (role === "control") keyboardPanel.focus({ preventScroll: true });
      return;
    }
    if (message.type === "protocol_error" || message.type === "control_error") {
      el("decision").textContent = `${message.type === "control_error" ? "CONTROL_ERROR" : "INPUT_REJECTED"}: ${message.message}`;
      return;
    }
    if (message.type === "session_snapshot") {
      latest = message;
      render(message);
    }
  });
  socket.addEventListener("close", () => {
    authenticated = false;
    el("role").textContent = "Disconnected";
    el("heartbeat").textContent = "Input disconnected";
    el("heartbeat").className = "pill danger";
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
    card.classList.toggle("disabled-control", disabled);
    card.setAttribute("aria-disabled", disabled ? "true" : "false");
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

  function render(state) {
    const physical = state.backend === "physical";
    const physicalSetup = state.backend === "physical_setup";
    const mode = state.orientation_mode || "";
    const downLocked = mode === "straight_down_locked";
    const cameraLocked = mode === "camera_plane_locked";
    const orientationLocked = downLocked || cameraLocked;
    const positionOnly = mode === "position_only";
    const orientationIndependent = mode === "elevation_roll";
    el("backend-label").textContent = `SO-101 / ${state.backend}`;
    el("arm").textContent = physical || physicalSetup ? "Enable torque" : "Arm simulation";
    el("arm").disabled = role !== "control" || physicalSetup || !state.input_fresh;
    el("arm").title = !state.input_fresh
      ? "Focus this dashboard tab and wait for Input fresh"
      : role !== "control"
        ? "Use Take control in this tab first"
        : "Enable follower torque";
    el("disarm").disabled = role !== "control" || physicalSetup || !state.armed;
    el("disarm").textContent = physical || physicalSetup ? "Disable torque" : "Disarm simulation";
    const transitionActive = Boolean(state.active_transition);
    const presetNames = state.preset_names || [];
    for (const [buttonId, presetName] of [["move-home", "home"], ["move-partial-home", "home"], ["move-fold", "fold"]]) {
      const button = el(buttonId);
      const available = presetNames.includes(presetName);
      button.hidden = !physical;
      button.disabled = role !== "control" || !state.input_fresh || !state.armed || transitionActive || orientationLocked || !available;
      button.title = !available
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
    el("heartbeat").textContent = state.input_fresh ? "Input fresh" : "Input stale";
    el("heartbeat").className = state.input_fresh ? "pill good" : "pill warn";
    const decision = state.last_decision;
    el("decision").textContent = decision ? `${decision.reason_code}: ${decision.message}` : "No command yet.";
    const xyz = state.measured_xyz_m?.map((value) => value * 1000) || null;
    el("control-x").textContent = xyz ? `${xyz[0].toFixed(1)} mm` : "—";
    el("control-y").textContent = xyz ? `${xyz[1].toFixed(1)} mm` : "—";
    el("control-z").textContent = xyz ? `${xyz[2].toFixed(1)} mm` : "—";
    el("control-elevation").textContent = state.elevation_deg == null ? "—" : `${state.elevation_deg.toFixed(1)}°`;
    el("control-roll").textContent = state.tool_roll_deg == null ? "—" : `${state.tool_roll_deg.toFixed(1)}°`;
    el("control-jaw").textContent = state.jaw_position == null ? "—" : `${state.jaw_position.toFixed(2)} units`;
    el("control-speed").querySelector("b").textContent = state.profile_boosted
      ? `${state.profile || "coarse"} (Shift max)`
      : state.profile || "—";
    const activeKeys = state.active_keys || [];
    document.querySelectorAll("kbd[data-codes]").forEach((node) => {
      const codes = (node.dataset.codes || "").split(" ").filter(Boolean);
      node.classList.toggle("active", codes.some((code) => activeKeys.includes(code)));
    });
    el("control-elevation-card").classList.toggle("disabled-control", !orientationIndependent);
    el("control-roll-card").classList.toggle("disabled-control", orientationLocked);
    el("control-roll-card").setAttribute("aria-disabled", orientationLocked ? "true" : "false");
    el("roll-jog-hint").classList.toggle("disabled-hint", !orientationIndependent);
    setToggleCard("toggle-position", positionOnly, downLocked || cameraLocked);
    setToggleCard("toggle-down", downLocked, cameraLocked);
    setToggleCard("toggle-camera", cameraLocked, downLocked || !state.camera_extrinsic_loaded);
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
      el("primary-camera-note").textContent = roles.includes("global")
        ? cameraLabel(globalCamera)
        : cameraErrors.global || "Global feed unavailable — choose another source";
      el("wrist-camera-note").textContent = roles.includes("wrist")
        ? cameraLabel(wristCamera)
        : cameraErrors.wrist || "Wrist feed unavailable — choose another source";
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
    sequenced("key_state_snapshot", { pressed_codes: [] });
  }

  const sendActiveHeartbeat = () => {
    const visible = !document.hidden;
    sequenced("heartbeat", { focus: visible, visible });
  };

  keyboardPanel.addEventListener("pointerdown", () => {
    keyboardPanel.focus({ preventScroll: true });
    sendActiveHeartbeat();
  });

  window.addEventListener("keydown", (event) => {
    if (role !== "control" || event.repeat) return;
    const controlled = ["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE", "KeyI", "KeyK", "KeyJ", "KeyL", "KeyU", "KeyO", "Digit1", "Digit2", "Digit3", "KeyM", "KeyP", "KeyR", "KeyC", "KeyT", "BracketLeft", "Backslash", "BracketRight", "ShiftLeft", "ControlLeft", "KeyH", "KeyF", "Space", "Backspace", "KeyG", "KeyV", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Escape"];
    if (!controlled.includes(event.code)) return;
    event.preventDefault();
    sendActiveHeartbeat();
    let directPresetRequest = false;
    if (latest?.backend === "physical") {
      const typedTransition = {
        KeyP: ["align_straight_down", "MOVE POINT DOWN"],
        KeyC: ["align_camera_plane", "MOVE CAMERA LEVEL"],
      }[event.code];
      const oneClickTransition = {
        BracketLeft: "wrist_roll_reference_minus_90",
        Backslash: "wrist_roll_reference",
        BracketRight: "wrist_roll_reference_plus_90",
      }[event.code];
      if (event.code === "KeyH") {
        const homeEvent = held.has("ShiftLeft") ? "request_home" : "request_home_preserve_wrist";
        send({ type: "request_transition", event: homeEvent, confirmed: true });
        directPresetRequest = true;
      } else if (event.code === "KeyF" && held.has("ControlLeft")) {
        send({ type: "request_transition", event: "request_fold", confirmed: true });
        directPresetRequest = true;
      } else if (oneClickTransition) {
        send({ type: "authorize_transition", event: oneClickTransition, confirmed: true });
      } else if (typedTransition) {
        const confirmation = window.prompt(`Keep Shift held and type ${typedTransition[1]} to start this physical trajectory:`) || "";
        send({ type: "authorize_transition", event: typedTransition[0], confirmation });
      }
    }
    if (event.code === "Space") {
      send({
        type: "marker_options",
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
    send({ type: "arm", confirmed: true });
  });
  el("take-control").addEventListener("click", () => {
    held.clear();
    send({ type: "take_control" });
  });
  el("disarm").addEventListener("click", () => send({ type: "disarm" }));
  el("move-home").addEventListener("click", () => {
    clearKeys();
    send({ type: "request_transition", event: "request_home", confirmed: true });
  });
  el("move-partial-home").addEventListener("click", () => {
    clearKeys();
    send({ type: "request_transition", event: "request_home_preserve_wrist", confirmed: true });
  });
  el("move-fold").addEventListener("click", () => {
    clearKeys();
    send({ type: "request_transition", event: "request_fold", confirmed: true });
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
      send({
        type: "reconfigure_camera",
        role: cameraRole,
        camera_key: cameraRole === "global" ? globalCameraKey : wristCameraKey,
        camera_resolution: cameraRole === "global" ? globalCameraResolution : wristCameraResolution,
      });
      return;
    }
    send({
      type: "connect_hardware",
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
    send({ type: "replay_physical", candidate_id: candidate, confirmation });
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
