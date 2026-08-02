# Unity project

Not created yet. This directory will hold the Unity project that renders the
arm. Setup steps, recorded here so they are reproducible:

## 1. Create the project

A 3D (URP or Built-in) project, Unity 2022.3 LTS or Unity 6. Create it *inside*
this directory so the `.gitignore` patterns (`unity/**/Library/` etc.) apply.

## 2. Install the URDF Importer

`Window -> Package Manager -> + -> Add package from git URL`:

```
https://github.com/Unity-Technologies/URDF-Importer.git?path=/com.unity.robotics.urdf-importer#v0.5.2
```

This is Unity's official importer. It parses a URDF and builds the GameObject
hierarchy — parented links, joint axes, meshes attached — so **the arm does not
need to be rigged by hand**.

Known warts, all reported upstream: re-importing the same URDF into an existing
prefab can fail (delete the generated `.asset`/`.meta` files and retry), and the
bundled `assimp` native plugin breaks non-desktop builds (deselect it in the
Inspector for those platforms).

## 3. Import the arm

Copy `arm_urdf/urdf/uorover_ik_urdf.urdf` and `arm_urdf/meshes/visual/*.STL`
from `rover_workspace` into `Assets/`, keeping the relative layout the URDF's
`package://arm_urdf/meshes/visual/...` paths expect. Then right-click the URDF
and choose *Import Robot from Selected URDF file*.

Expect the chain `base_footprint -> L1 -> L2 -> L3 -> L4 -> L5 -> L6 -> L7`
with joints `q1..q6`. It will appear at **zero pose**, which does not resemble
the CAD screenshot — that is correct, the CAD is modelled in a posed state.

## 4. Drive it with transforms, not physics

The importer attaches `ArticulationBody` components, which are PhysX joints for
dynamics simulation. This viewport is a *command mirror*, not a physics sim, so
ignore or strip them and write plain local rotations instead. That is more
predictable and sidesteps questions about PhysX articulations under WebGL.

`ArmRig.cs` should expose exactly one entry point:

```csharp
public void SetJoints(string csv)   // six radians, q1..q6 order
```

Six numbers in, six local rotations out. It must not know anything about the
`/arm_cmd` protocol — mapping, velocity scale, and direction signs all live in
Python (`gui/arm_sim.py`) precisely so they can be tuned without a rebuild.

## 5. Validate in the Editor first

Add a debug keyboard handler and confirm every joint turns the right way about
the right axis *before* touching the web integration. Debugging a wrong axis and
a broken transport at the same time is miserable.

## 6. WebGL build

Build into `webgl/` at the repo root (not `unity/**/Build/`, which is ignored).
In the WebGL template's `index.html`, expose the instance globally so the
dashboard page can reach it:

```javascript
createUnityInstance(canvas, config, (progress) => { /* ... */ })
  .then((unityInstance) => {
    window.unityInstance = unityInstance;
  });
```

The dashboard serves the build same-origin, so it can call
`iframe.contentWindow.unityInstance.SendMessage('ArmRig', 'SetJoints', csv)`
directly. No WebSocket bridge and no extra port.
