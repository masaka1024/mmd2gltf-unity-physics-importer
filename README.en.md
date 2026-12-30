# mmd2gltf-unity-physics-importer

**[日本語](README.md) | English**

<!-- mmd2gltf-ecosystem:start -->
> **The mmd2gltf ecosystem** — Convert an MMD model (PMX/VMD) to `.glb` once, and bring it into **Unity, Unreal Engine 5, or Blender** as is, with physics (secondary motion) and materials (toon/sphere). MMD-specific data that glTF cannot express is kept under `extras.mmd` as the original values, and each importer reads it to rebuild the model on the engine side.
>
> ```
> PMX / VMD
>    │  convert (mmd2gltf-gui or mmd2gltf-cs)
>    ▼
> .glb + extras.mmd   ← converted only once
>    │
>    ├─▶ Unity   … mmd2gltf-unity-physics-importer
>    ├─▶ UE5     … mmd2gltf-ue5-physics-importer
>    └─▶ Blender … mmd2gltf-blender-physics-importer
> ```
>
> | Goal | Use |
> |---|---|
> | Convert first (Windows EXE available) | [mmd2gltf-gui](https://github.com/masaka1024/mmd2gltf-gui) — Python. GUI / CLI |
> | Convert (C#, with built-in physics bake) | [mmd2gltf-cs](https://github.com/masaka1024/mmd2gltf-cs) — same output format as gui; bakes secondary motion with the in-house engine |
> | Run it in Unity | [mmd2gltf-unity-physics-importer](https://github.com/masaka1024/mmd2gltf-unity-physics-importer) — Editor extension. Bundled Bullet-compatible engine (no PhysX) |
> | Run it in Unreal Engine 5 | [mmd2gltf-ue5-physics-importer](https://github.com/masaka1024/mmd2gltf-ue5-physics-importer) — C++ plugin. C++ port of the same engine (no Chaos) |
> | Run it in Blender | [mmd2gltf-blender-physics-importer](https://github.com/masaka1024/mmd2gltf-blender-physics-importer) — Add-on. Ships a C++ build of the same engine (Blender's built-in Bullet is also selectable) |
> | View it in a browser / on the desktop | [FacetGL](https://github.com/masaka1024/facetgl) — Viewer (web version available). Opens `.glb` files with `extras.mmd` in MMD shading, and runs physics (experimental) on the same engine |
> | (Library) the physics engine itself | [mmd2gltf-cs-physics](https://github.com/masaka1024/mmd2gltf-cs-physics) — Bullet 2.75-compatible engine used by cs / Unity (UE5, Blender and FacetGL use ports of it). Not used directly |
>
> Secondary-motion behavior matches across Unity, UE5 and Blender (default in-house engine) because they share the same engine. In Blender, the in-house engine is available only on Windows x64 and macOS arm64; elsewhere (Intel Mac, Linux, etc.) it falls back to Blender's built-in Bullet automatically. In Bullet mode the motion is close but not identical.
>
> Full picture (data flow, how the physics engine is ported, which schema version each repository supports): [ECOSYSTEM.en.md](https://github.com/masaka1024/mmd2gltf-gui/blob/main/ECOSYSTEM.en.md)
>
> **This repository**: The side that brings the `.glb` into **Unity**.
<!-- mmd2gltf-ecosystem:end -->

A Unity Editor extension that reads the MMD-specific data preserved in the `extras` region of a glTF (`.glb`) exported by `mmd2gltf-gui` — rigid-body physics settings and toon/sphere material settings — and converts them into something that actually runs in Unity.

> **Note**: This tool depends on the specific GLB layout produced by `mmd2gltf-gui` (custom data preserved under `extras.mmd`). It will not work with output from generic glTF exporters.

> **This is an unofficial, independent personal project.**
> It is not affiliated with, endorsed by, or supported by MikuMikuDance (Yu Higuchi),
> PmxEditor (Kyokuhoku-P), Bullet Physics, or any model/motion author. Names such as
> "MMD" and "PMX" are used only to refer to the formats and to the software being compared
> against. Behavioural parity is a goal, not a guarantee.

---

## Features

### Physics

Reads PMX rigid bodies and joints and drives them with a **custom Bullet-compatible physics engine** (`Assets/MMD_Scripts/MmdPhysics/`, bundled). One button wires everything up and secondary animation (hair, skirts, ribbons) comes alive.
MMD behaviour is the target, but this is **not on par with it** (see "Known limitations").

- Reproduces PMX rigid bodies, joints, and physics modes (bone-follow / dynamic / dynamic + bone position merge)
- Pure C#; no native dependency (no BulletSharp etc.)
- Unity's PhysX is not used (see "Migration from PhysX" below)

### Materials

- Automatic conversion to [lilToon](https://github.com/lilxyzw/lilToon) (URP)
- Restores MMD toon textures, sphere maps (add/multiply), and outlines
- Extracts toon/sphere textures directly from the GLB binary (UniGLTF does not import them)
- Supports MMD's shared toons (`toon01`–`toon10`) using images you supply
- Results are saved as standalone `.mat` assets that survive re-import

### In-game hitboxes

Generates **detection-only colliders** from the PMX rigid-body definitions. These are separate from the physics simulation and are meant for hit detection in shooters/action games.

- Selectable scope (body parts only / hair & skirt only / all)
- Creates `isTrigger` colliders and **no Rigidbody**. They are simply parented to bones, so they add no physics cost and follow whether the bone is driven by the Animator or by physics
- Identify what was hit via `MmdHitbox.PartName` (`頭` / `上半身2` / `右ひざ` …)

```csharp
void OnTriggerEnter(Collider other) {
    var hit = other.GetComponent<MmdHitbox>();
    if (hit == null) return;
    damage *= hit.PartName == "頭" ? 2f : 1f;   // per-part damage
}
```

### Diagnostics

- **Clip inspector** — detects AnimationClip curves targeting secondary-animation bones and can produce a stripped copy
- **Skin binding inspector** — cross-checks SkinnedMeshRenderer bone references against the physics-driven bones
- Raw JSON dumps from the GLB (joints / materials / texture mapping / bone rotations)

### UI

- Japanese / English toggle

---

## Requirements

- Unity with the Universal Render Pipeline (targeting Unity 6)
- [UniGLTF](https://github.com/vrm-c/UniVRM) for glTF import (recommended; physics also works with Unity's standard glTF importer)
- [lilToon](https://github.com/lilxyzw/lilToon) for material conversion (not needed if you only want physics)
- A `.glb` produced by `mmd2gltf-gui`

### Importing the `.glb`: UniGLTF recommended (physics works with other importers too)

**UniGLTF** is recommended; material conversion (toon/sphere) has been tested with UniGLTF. Physics also
works correctly when the `.glb` is imported with Unity's standard glTF importer (**glTFast**, from the
Package Manager).

**Background** — importers apply different axis conversions. `mmd2gltf` **flips Z** when converting PMX
to glTF, and UniGLTF **flips Z again** when importing into Unity, so the two cancel and Unity bone
coordinates equal native PMX coordinates. glTFast **flips X** instead, so the skeleton ends up rotated
180° about Y relative to PMX. Previously this could not be absorbed, and with glTFast hair and skirts
swung around to the front of the body.

Now, **Wire Physics** (step 1) detects the import path from the bone layout and stores it in
`MmdPhysicsBehaviour`'s `Import Axis` (`Identity` = UniGLTF, `RotateY180` = glTFast, etc.). The coordinate
bridge to the physics engine follows this value. Every supported convention keeps the Y axis (the
direction of gravity), so **the physics results are the same as with UniGLTF**. Bones are matched by skin
order rather than by name, so the numeric suffixes glTFast adds to duplicate bone names do not matter.

**Differences when importing with glTFast**

- The whole model appears rotated 180° about Y (facing backwards). Physics stays consistent; rotate the
  model root if needed.
- Material conversion has not been tested with glTFast. If materials look wrong, use UniGLTF.
- UniGLTF does not read sparse morph targets correctly (see "Known limitations"). glTFast does not have
  this issue, but `morph_mode="dense"` is still recommended for export.

**How to check which importer is in use** — select the `.glb` and read the Inspector header.

| Header | Importer |
|---|---|
| `<name> Import Settings (Glb Scripted Importer)` | UniGLTF |
| `<name> Import Settings (Gltf Importer)`, etc. | Another importer (glTFast, etc.) |

If you reimport the `.glb` with a different importer, **redo the physics wiring** so the import path is
detected and stored again.

UniGLTF's axis setting is a **per-machine** preference
(`Edit > Preferences > UniGLTF > Default Invert axis`); it is not stored in the project. When a `.glb`
has `Reverse Axis` set to `Default`, that machine-wide preference is used (the default is **`Z`**). The
detection at wiring time absorbs a changed setting, but redoing the wiring is the safe choice when you
start working on a different machine.

> `MmdPhysicsBehaviour` also checks the bone layout on startup (`Check Import Convention`, on by default)
> and logs a warning if it disagrees with the stored `Import Axis`. If `Import Axis` is left at `Auto`,
> the startup detection result is used as-is.

---

## Setup

**Copy the contents of `Assets/` into your project's `Assets/`.**

```
Assets/
  Editor/                     Editor extensions (importer window, diagnostics)
  MMD_Scripts/
    MmdHitbox.cs              Hitbox marker (runtime)
    FreeCameraController.cs   Free camera for inspection
    MmdPhysics/               Physics engine (Core / Pmx / Unity)
```

> Everything under `Editor/` is editor-only. Everything under `MMD_Scripts/` is needed at runtime, so it must stay **outside** any `Editor` folder (otherwise you get missing references at play time).

To restore shared toons, place `toon01.bmp`–`toon10.bmp` (shipped with MMD) anywhere under `Assets` — they are located by filename.

---

## Starting work on another PC

The Unity project itself is not distributed (models cannot be redistributed and are large).
On another machine you create a fresh project, drop this repository in, and carry the models by hand.

**This repository is all you need** — the physics engine is bundled, so there is no need to clone the
engine repository separately (do that only if you intend to modify the engine itself).

1. Create a new Unity project (URP template, Unity 6)
2. Install **UniGLTF** and **lilToon** (see "Requirements")
3. Clone this repository and copy the contents of `Assets/` into your project's `Assets/`

   ```bash
   git clone https://github.com/masaka1024/mmd2gltf-unity-physics-importer.git
   ```

4. Carry your model `.glb` files over by hand (USB / cloud / re-export from the original PMX)
5. Import the GLB, place it in the scene, then run **[1] physics → [2] materials → [3] hitboxes**

### What is not in git

| | Notes |
|---|---|
| Model `.glb` files | Not redistributable. Re-export from the original `.pmx` with `mmd2gltf-gui` if needed |
| Shared toons `toon01`–`toon10.bmp` | Ship with MMD |
| Scenes and converted materials | Regenerated by step 5 |
| Layers in ProjectSettings | The `MMDHitbox` layer is created automatically by step 3 |

### Sending changes back

Copy `Assets/Editor/` and `Assets/MMD_Scripts/` into this repository and commit. The Unity project is
not under version control, so this repository is the only sharing path.

**If you changed the engine (`Assets/MMD_Scripts/MmdPhysics/`), mirror the change into the source of
truth as well** (https://github.com/masaka1024/mmd2gltf-cs-physics).

---

## Usage

1. Import the `.glb` and place the model in the scene
2. Open **`MMD Physics > インポーター`** from the menu
3. Assign the scene model to the target field
4. **[1] Wire / Re-wire Physics** — this alone makes physics work
5. **[2] Convert Materials to lilToon** — independent of physics, run any time
   - If a tube-shaped transparent part (e.g. sleeves) shows two opacity levels, select its `.mat` in the Project and press **"Set Selected Transparent Materials to Single-Layer & Lock"** (one layer from outside, inner surface still visible from inside). It gets the label `MmdKeepRender`, and re-running [2] keeps its render state (transparency mode, culling, queue). "Unlock" returns it to the importer's choice.
6. **[3] Build Hitboxes** — only if you need them

Fine-tuning of physics (timestep, penetration handling) lives on the `MmdPhysicsBehaviour` component added by step 1.

### Building a player (APK / exe)

**Always run [1] Wire / Re-wire Physics before you build** — once for every model in the scene.

Step 1 extracts the part of the GLB the physics needs (the JSON chunk: `extras.mmd` plus the bone
hierarchy), writes it to `Assets/MmdPhysicsData/<model>.mmdphys.bytes`, and assigns it to the
**`Physics Data`** field of `MmdPhysicsBehaviour`. That asset ships inside the build, so it can be
read on an Android device. It is 1-3% of the original GLB (0.3-1.7 MB measured). The bytes are the
original GLB's JSON chunk verbatim, so the result is identical to reading the `.glb` in the editor.

> **Scenes wired before 2026-09-04 must be re-wired.** Earlier versions stored only the absolute
> path to the `.glb` (`Glb Path`). A Unity build does **not** contain the source `.glb`, and the
> editor's absolute path does not exist on the device, so **physics works in the editor but nothing
> moves in the APK**. If you build with an empty `Physics Data`, the player logs an error at runtime
> explaining the cause and the fix (`adb logcat -s Unity`).

---

## Migration from PhysX (2026-08-10)

Earlier versions drove secondary animation with Unity `Rigidbody` + `ConfigurableJoint` (PhysX) and exposed 49 tuning sliders (springs, damping, soft limits, per-part dials).

The custom Bullet-compatible engine now produces **noticeably closer-to-MMD behaviour than the PhysX
path did in practice**, so **the PhysX path has been removed** to avoid maintaining two implementations.

> This does not mean it matches MMD. Numerical fidelity has only ever been validated against a
> a single model (model A), those numbers predate recent fixes, and some aspects — such as jitter at rest —
> are still **worse** than MMD (see "Known limitations").

| | Old | Current |
|---|---|---|
| Physics | Unity PhysX | Custom Bullet-compatible engine |
| Steps | bodies → joints → materials | wire physics → materials |
| Tuning sliders | 49 | 0 (physics settings moved to `MmdPhysicsBehaviour`) |
| Importer window | 3,541 lines | 1,160 lines |

**When updating from an older version**, manually remove any leftover `Rigidbody` / `ConfigurableJoint` components and the deleted helper scripts (`MmdGravity`, `MmdPhysicsWarmup`, `MmdCollisionMask`, …) from your scenes. Otherwise you will be left with `Missing (Mono Script)` entries and orphaned components.

---

## About the physics engine

The bundled `Assets/MMD_Scripts/MmdPhysics/` is a copy of an engine developed in its own repository.

**Source of truth: https://github.com/masaka1024/mmd2gltf-cs-physics**

> ⚠ **Fixes must be applied to both repositories.** After changing the engine, mirror the change into
> `Assets/MMD_Scripts/MmdPhysics/` here (the two are kept file-for-file identical).
> Design notes, measurements, and "things we tried that failed" live in the engine repo's `docs/`.

**Update of 2026-12-26/27** — two things were fixed in how the bundled engine handles contacts
([mmd2gltf-cs-physics Issue #4](https://github.com/masaka1024/mmd2gltf-cs-physics/issues/4)).

- The distance of contact points kept from the previous step had the wrong sign, so gaps and overlaps were swapped
- The engine-specific setting `SymmetricBreakingDistance`, which discards contact points, is now off by default
  (when on, boxes resting on the floor sink into it)

**Hair, skirts and capes may move differently than before the update.** The comparison figures
for skirts and hair have not been measured again yet.

Layout differs slightly: the engine repo uses `Assets/MmdPhysics/{Core,Pmx,Unity,DevTools}`, while here it is
`Assets/MMD_Scripts/MmdPhysics/{Core,Pmx,Unity}` (the two `DevTools` files sit in `Unity/`; contents are identical).

---

## Known limitations

- **Jitter at rest**: secondary animation vibrates slightly more than MMD even when nearly static. This is an open issue in the engine (position correction feeds energy back into real velocity). See "静止時のジッタ" in the engine repo README.
- **Skirt physics**: approximated with simple sphere/box/capsule colliders, so collision and interpenetration are less natural than for hair.
- **`ambient` / `specular`**: lilToon has no equivalent of MMD's coloured highlight, so these are unsupported.
- **Shared toons**: the images are not included here (they ship with MMD). You must supply them.
- **UniGLTF morph import**: models exported with `morph_mode="sparse"` may show broken morphs — UniGLTF does not read sparse morph targets correctly. Use `morph_mode="dense"`.

---

## Design background

The tool started by creating dedicated rigid-body objects and writing their poses back to bones every frame, then was rebuilt around attaching `Rigidbody` directly to bones (inspired by [mmd-for-unity](https://github.com/ousttrue/mmd-for-unity)) on PhysX. It now replaces the physics itself with the custom engine.

Physics results are written back to bones in **`LateUpdate`**. Writing in `FixedUpdate` lets the Animator overwrite them every frame whenever the clip has curves for secondary-animation bones — even constant rest-pose keys are enough to hide the physics completely.

`extras.mmd`: implements [schema V1.2.0](https://github.com/masaka1024/mmd2gltf-gui/blob/V1.2.0/mmd2gltf/extrasMmd_schema.md) (does not use `bones`, added in V1.3.0; V1.3.0 output loads as is).

---

## Credits

- Physics design originally referenced [mmd-for-unity](https://github.com/ousttrue/mmd-for-unity)
- Material conversion uses [lilToon](https://github.com/lilxyzw/lilToon)
- Input `.glb` files are expected from `mmd2gltf-gui` (PMX/VMD → glTF 2.0 converter)

## License

MIT License / Copyright (c) 2026 masaka1024 — see [LICENSE](LICENSE) for the full text.
