# Dashboard controller and keyboard QA

- Source visual truth: `/var/folders/vk/z4twy29x14n74bgx7rn1gyym0000gn/T/codex-clipboard-05a941ea-71a2-4c5d-ad31-c7339b7e08b0.png`
- Browser implementation capture: `/private/tmp/so101-controller-after.png`
- Focused implementation crop: `/private/tmp/so101-implementation-controller-crop.png`
- Combined comparison: `/private/tmp/so101-controller-comparison.png`
- Source pixels: 2506 x 286; normalized to 2048 px wide for comparison.
- Implementation pixels: 2048 x 1000 at a 2048 x 1000 CSS viewport, device pixel ratio 1.
- State: dark physical dashboard, disarmed, observer tab, live actuator telemetry, focused controller/keyboard region.

## Findings

No actionable P0, P1, or P2 mismatch remains for the requested change.

- Fonts and typography: the existing dashboard family, weights, hierarchy, and monospace control values are preserved. Values remain legible at the reference wide layout.
- Spacing and layout rhythm: removing the duplicate six-row definition list lets actuator health begin directly below the controller header. The controller and keyboard panels remain aligned and balanced.
- Colors and visual tokens: the existing dark panel, border, muted, accent, warning, and disabled tokens are unchanged.
- Image quality and assets: this change introduces no image asset. Both live camera frames retain `object-fit: contain`; the controller-region comparison does not require an asset crop judgment.
- Copy and content: X/Y/Z display `mm`, elevation and tool roll display degrees, jaw opening displays actuator `units`, toggle values display ON/OFF, and the categorical jog selector is explicitly titled `Jog speed profile`.

Focused comparison was required because the source is a crop of the duplicated controller summary. The combined evidence shows those rows in the source and their absence in the implementation while the same values remain on the keyboard cards with units.

## Interaction and runtime checks

- The live loopback page reloaded and produced a current physical snapshot.
- Camera source/resolution controls, Arm/Disarm state, observer lease state, all keyboard cards, and actuator telemetry rendered.
- Browser console warning/error log: empty.
- Arm and Take control were not clicked; physical torque and control ownership were not changed during visual QA.

## Comparison history

- Initial requested defect: Mode, Profile, XYZ, Elevation, Tool roll, and Jaw were duplicated in Controller and keyboard control.
- Fix: removed the Controller summary list and its stale DOM updates/CSS; added explicit jaw actuator units and clarified the jog profile label.
- Post-fix evidence: `/private/tmp/so101-controller-comparison.png` shows the source duplicate rows above the revised Controller/keyboard region. No P0/P1/P2 difference remains.

## Implementation checklist

- [x] Remove duplicate pose/mode/profile rows from Controller.
- [x] Keep actuator health, Arm/Disarm, and latest decision in Controller.
- [x] Keep semantic live values in the keyboard grid.
- [x] Add units where applicable.
- [x] Verify wide layout and console state in the live browser.

final result: passed
