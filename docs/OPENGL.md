# OpenGL in Drone Simulator

How the application uses OpenGL: how the context is created and checked, how Qt and the
Qt-free renderer share it, which GPU objects exist and who owns them, how shaders are built,
and what every pass of a frame does on the GPU, binding by binding.

The description matches version 0.5.0 plus the `refactor_opengl` branch: one OpenGL context,
owned by the 3D view's own window, with the HUD drawn by the renderer. File references are
relative to the repository root. [FRAME_PIPELINE.md](FRAME_PIPELINE.md) explains the whole frame (threads,
simulation, snapshots, cameras). This document goes one level deeper, into the OpenGL side
only.

The diagrams are written in [Mermaid](https://mermaid.js.org/). GitHub, GitLab and most
Markdown editors draw them. Build a PDF with the diagrams drawn with
`scripts/docs/md_to_pdf.sh docs/OPENGL.md`.

## Contents

1. [Overview](#1-overview)
2. [Layers: Qt, the viewport and the renderer](#2-layers-qt-the-viewport-and-the-renderer)
3. [Context creation and checks](#3-context-creation-and-checks)
4. [Loading functions without Qt: glad](#4-loading-functions-without-qt-glad)
5. [Contexts and their life cycle](#5-contexts-and-their-life-cycle)
6. [GPU objects and ownership](#6-gpu-objects-and-ownership)
7. [Shaders](#7-shaders)
8. [Coordinates and precision](#8-coordinates-and-precision)
9. [Reversed-Z depth](#9-reversed-z-depth)
10. [Bindings: uniform blocks, storage buffers, textures](#10-bindings-uniform-blocks-storage-buffers-textures)
11. [Vertex formats](#11-vertex-formats)
12. [One view, pass by pass](#12-one-view-pass-by-pass)
13. [Atmosphere look-up tables](#13-atmosphere-look-up-tables)
14. [Cascaded shadow maps](#14-cascaded-shadow-maps)
15. [Terrain chunks and orthophoto textures](#15-terrain-chunks-and-orthophoto-textures)
16. [Objects, water, sky, stars and precipitation](#16-objects-water-sky-stars-and-precipitation)
17. [HDR targets, resolve, exposure and tone mapping](#17-hdr-targets-resolve-exposure-and-tone-mapping)
18. [Insets and the 2D overlay (HUD)](#18-insets-and-the-2d-overlay-hud)
19. [GPU state per pass](#19-gpu-state-per-pass)
20. [Synchronisation and memory barriers](#20-synchronisation-and-memory-barriers)
21. [Caches, eviction and GPU memory](#21-caches-eviction-and-gpu-memory)
22. [Debugging, statistics and tests](#22-debugging-statistics-and-tests)
23. [Source map](#23-source-map)

## 1. Overview

The application needs an **OpenGL 4.5 core profile** context. Every GPU object is made with
Direct State Access (DSA: `glCreate*`, `glNamed*`, `glTexture*`), so objects are changed
without being bound first. The scene is drawn in physical units (luminance in cd/m²,
illuminance in lux) into an offscreen **HDR, multisampled, reversed-Z** target. A compute
shader measures it, and a full-screen pass tone-maps it into the window's back buffer. The
renderer then draws the HUD over it as a 2D overlay, in the same context, and the viewport
swaps the buffers. There is no `QPainter` and no Qt composition context on the frame's path.

```mermaid
flowchart LR
    subgraph QT["Qt (src/app)"]
        MAIN["main.cpp<br/>QSurfaceFormat 4.5 core"]
        VP["Viewport<br/>QWindow + QOpenGLContext"]
    end
    subgraph SIM["ds::sim (no Qt)"]
        HUD["hud_overlay<br/>HUD, inset frames,<br/>compass, attribution"]
    end
    subgraph GFX["ds::graphics (no Qt)"]
        R["Renderer"]
        SL["ShaderLibrary"]
        GL["gl:: RAII handles"]
        OT["OrthoTextures"]
        OV["Overlay + GlyphAtlas<br/>(FreeType SDF)"]
    end
    subgraph GPU["GPU"]
        CS["Compute:<br/>LUTs, histogram, exposure"]
        RS["Raster:<br/>shadows, terrain, objects,<br/>water, sky, stars, rain"]
        OP["Raster:<br/>2D overlay"]
        FB[("Window back buffer<br/>(default framebuffer)")]
    end
    SHD[/"assets/shaders/*.vert .frag .comp .glsl"/]

    MAIN --> VP
    VP -- "initialize(loader)<br/>loadResources()<br/>renderFrame(FrameInput)<br/>renderOverlay(Overlay)" --> R
    VP -- "drawHud()" --> HUD --> OV
    R --> SL
    SL -- "read and #include" --> SHD
    R --> GL
    R --> OT
    R --> CS
    R --> RS
    R --> OP
    OV --> OP
    RS --> FB
    CS --> FB
    OP --> FB
    VP -- "swapBuffers" --> FB
```

## 2. Layers: Qt, the viewport and the renderer

The graphics module (`src/core/graphics`) does not depend on Qt (SPECIFICATION §3.1). Its
public headers do not expose GL or glad types either: `glad`, `OpenGL::GL` and FreeType are
linked `PRIVATE` (`src/core/graphics/CMakeLists.txt`). The Qt side passes in only four things:

| From Qt | Type in `renderer.hpp` | What it is |
|---|---|---|
| A function resolver | `GlProcLoader` + `void* user` | wraps `QOpenGLContext::getProcAddress` |
| The target framebuffer | `FrameTarget` | `QOpenGLContext::defaultFramebufferObject()` (0: the window's back buffer), size in device pixels |
| The frame description | `FrameInput` | camera, sky, terrain chunks, objects, lights, weather, exposure |
| The 2D overlay | `Overlay` (`overlay.hpp`) | triangles of the HUD, built by `ds::sim::drawHud()` without Qt |

```mermaid
classDiagram
    direction LR
    class Viewport {
        <<QWindow>>
        exposeEvent()
        event(UpdateRequest)
        initializeGl()
        renderNow()
        recreateContext()
        releaseGl()
        renderScene(target)
        renderInsets(sim, target, frame)
        drawOverlay(sim, camera)
        grabFramebuffer() QImage
        -unique_ptr~QOpenGLContext~ context_
        -unique_ptr~Renderer~ renderer_
        -HudFonts hudFonts_
        -Overlay overlay_
    }
    class Renderer {
        +initialize(GlProcLoader, void*) Result~GlInfo~
        +loadResources(RendererResources) Result
        +releaseResources()
        +reloadChangedShaders() Result~bool~
        +setSettings(RenderSettings)
        +renderFrame(FrameTarget)
        +renderFrame(FrameTarget, FrameInput)
        +renderInset(FrameTarget, ViewRect, FrameInput)
        +renderOverlay(FrameTarget, Overlay)
        +readPixels(FrameTarget) RgbaImage
        +readExposure() ExposureReadout
        +lastStats() FrameStats
        -unique_ptr~Impl~ impl_
    }
    class Impl {
        ShaderLibrary shaders
        Buffer frameUbo, atmosphereUbo, shadowUbo, lightUbo, weatherUbo
        Buffer exposureSsbo, starsSsbo
        VertexArray emptyVao, terrainVao, objectVao
        Texture transmittance, multiScatter, skyView, moonAlbedo, shadowMap
        HdrTargets mainTargets, insetTargets
        map chunks, meshes
        OrthoTextures ortho
        OverlayTargets overlayTargets
        Texture glyphs
        Buffer overlayVertices
    }
    class ShaderLibrary {
        +add(name, stages) index
        +buildAll()
        +reloadChanged()
        +program(index) GLuint
    }
    class HdrTargets {
        Texture sceneColor, sceneDepth, resolved
        Framebuffer sceneFbo, resolveFbo
        create(w, h, msaa)
    }
    class OrthoTextures {
        +beginFrame(streamer, frame)
        +prepare(chunks)
        +slotsFor(id, slots) bool
        +texture() GLuint
    }
    class Overlay {
        +fillPolygon / strokePolyline / text ...
        +vertices() Vertex[]
        +commands() Command[]
    }
    class GlyphAtlas {
        +glyph(char32_t) Glyph
        +pixels() R8
        +version()
    }
    Viewport --> Renderer
    Viewport *-- Overlay
    Overlay --> GlyphAtlas
    Renderer ..> Overlay : renderOverlay
    Renderer *-- Impl
    Impl *-- ShaderLibrary
    Impl *-- HdrTargets
    Impl *-- OrthoTextures
```

All `Renderer` methods, its destructor included, must run on the thread that owns the current
context: the Qt GUI thread. The same holds for `GlyphAtlas`, which rasterises glyphs on first
use.

## 3. Context creation and checks

```mermaid
sequenceDiagram
    autonumber
    participant M as main()
    participant QF as QSurfaceFormat
    participant CK as checkOpenGlContext
    participant W as Viewport (QWindow)
    participant R as Renderer

    M->>QF: setDefaultSurfaceFormat(debug)<br/>4.5 core, depth 24, stencil 8, samples 0,<br/>ResetNotification
    Note over M,QF: before QApplication exists
    M->>CK: probe with a QOffscreenSurface
    CK->>CK: glGetIntegerv MAJOR, MINOR, PROFILE_MASK
    alt below 4.5 or not core
        CK-->>M: error, fatal dialog, exit
    end
    M->>W: MainWindow builds the viewport,<br/>loads the HUD font (FreeType),<br/>embeds it with createWindowContainer
    Note over W: first exposeEvent
    W->>W: initializeGl: new QOpenGLContext,<br/>create, makeCurrent(this)
    W->>R: initialize(resolveGlFunction, context)
    R->>R: gladLoadGLUserPtr, check version again,<br/>enable KHR_debug if a debug context
    W->>R: loadResources(shaders dir, moon texture)
    W->>W: renderNow: frame, swapBuffers, scheduleFrame
```

**Surface format** (`src/app/main.cpp:41`). OpenGL 4.5, core profile, 24-bit depth, 8-bit
stencil, and **no multisampling**: the window only receives the tone-mapped image and the
overlay, while multisampling happens in the renderer's own HDR and overlay targets (sections
17 and 18). The `ResetNotification` option lets a lost graphics device show up as an invalid
context (section 5). With `--gl-debug`, or in Debug builds, the context also gets the
`DebugContext` option.

**Early probe** (`src/app/opengl_check.cpp`). Before any window exists, a throw-away context on
a `QOffscreenSurface` is queried with `glGetIntegerv`. The format Qt reports is not trusted:
some platforms echo the requested format even when they created a legacy context. If the
version or profile is wrong, the user gets a dialog naming the detected version, renderer and
vendor, and the application exits.

**Second check** (`Renderer::initialize`, `src/core/graphics/renderer.cpp:64`). The same
checks run again on the real context, because the viewport's context may differ from the probe.
The result is a `GlInfo` (version, vendor, renderer, core, debug), shown in the status bar
through `Viewport::glReady`.

## 4. Loading functions without Qt: glad

The renderer calls OpenGL through [glad 2](https://github.com/Dav1dde/glad), generated for
`gl:core=4.5` with the `GL_KHR_debug` extension (`third_party/glad`). glad has no idea of
Qt. The viewport gives it a C function that forwards to Qt:

```cpp
// src/app/viewport.cpp:37
graphics::GlProcAddress resolveGlFunction(void* user, const char* name) {
    return static_cast<QOpenGLContext*>(user)->getProcAddress(name);
}
// ...
renderer_->initialize(&resolveGlFunction, context_.get());
```

`GlProcLoader` has exactly the signature of glad's `GLADuserptrloadfunc`, so
`gladLoadGLUserPtr(loader, user)` fills every `gl*` pointer for the current context.

```mermaid
flowchart LR
    R["Renderer::initialize"] -- "gladLoadGLUserPtr(loader, ctx)" --> G["glad<br/>gl.c"]
    G -- "for each name:<br/>loader(ctx, 'glCreateBuffers')" --> L["resolveGlFunction"]
    L -- "getProcAddress" --> Q["QOpenGLContext"]
    Q -- "address" --> D["Driver<br/>libGL / libGLX / EGL"]
    G -. "fills function pointers" .-> R
```

Qt's own `QOpenGLFunctions` are used in one place only: the early probe, which runs before the
renderer exists.

## 5. Contexts and their life cycle

### How many contexts

The application has **one** OpenGL context while it runs, plus a second that exists only for
a moment at start-up.

| # | Context | Created by | Lives | Purpose |
|---|---|---|---|---|
| 1 | Start-up probe | `checkOpenGlContext()` (`src/app/opengl_check.cpp:41`): a local `QOpenGLContext` on a `QOffscreenSurface` | a few milliseconds, inside that function | Checks that a 4.5 core context can be created. Draws nothing; the renderer never uses it |
| 2 | **Viewport context** | `Viewport::initializeGl()` (`src/app/viewport.cpp`), on the first exposure of the viewport window | the whole session (replaced if the graphics device is lost, see below) | The only context that draws. Every GPU object of section 6 lives in it, the HUD's included. It renders straight into the window's back buffer and the viewport swaps the buffers |

```mermaid
flowchart TB
    subgraph START["Start-up only"]
        C1["1 Probe context<br/>QOffscreenSurface<br/>glGetIntegerv version, profile"]
    end
    subgraph RUN["Whole session"]
        MW["MainWindow (QWidget, raster)<br/>central widget:<br/>createWindowContainer(viewport)"]
        VW["Viewport (QWindow)<br/>OpenGLSurface, native child window"]
        C2["2 Viewport context<br/>QOpenGLContext owned by Viewport<br/>Renderer: shaders, buffers, textures,<br/>HDR, shadow and overlay FBOs, glyphs"]
        BB[("Back buffer<br/>default framebuffer 0<br/>= FrameTarget.framebuffer")]
        WIN[["Window on screen"]]
    end
    C1 -. "destroyed before<br/>the window exists" .-> C2
    MW --> VW
    VW -- "owns" --> C2
    C2 -- "main view, insets,<br/>2D overlay (HUD)" --> BB
    BB -- "swapBuffers (V-Sync)" --> WIN
```

- **No composition context.** The main window has no `QOpenGLWidget`, so Qt draws all widgets
  with its raster engine and never creates an OpenGL context of its own. The 3D view is a
  native child window (`QWindow` with an `OpenGLSurface`) that the main window embeds with
  `QWidget::createWindowContainer()`; the window system composes it with the widgets.
- **No offscreen copy.** The viewport draws into the window's back buffer directly (with a
  `QOpenGLWidget`, Qt drew into an FBO and then copied it into the window with a second,
  shared context). After the frame the viewport calls `swapBuffers()`, then
  `doneCurrent()`: the context is current only while a frame is being drawn.
- **No `QPainter`.** The HUD, the inset frames, the compass and the map data attribution are
  drawn by the renderer's overlay pass (section 18) in the same context.
- The picture-in-picture insets add no context: they draw into the same back buffer after
  the main view.
- The integration tests `tests/integration/scene_render_test.cpp` and
  `hud_overlay_test.cpp` make their own offscreen `QOpenGLContext` with a
  `QOpenGLFramebufferObject`, so the renderer runs there without a window.

### Context formats

Both contexts ask for **OpenGL 4.5, core profile**. `main()` calls
`setDefaultSurfaceFormat()` (`src/app/main.cpp:41`) before the `QApplication` exists, which
makes 4.5 core the default format of the process. The start-up probe uses that default; the
viewport sets it on its window (`setFormat(QSurfaceFormat::defaultFormat())`) and creates its
context with the window's `requestedFormat()`.

| # | Context | Format it asks for | Checked |
|---|---|---|---|
| 1 | Start-up probe | `QSurfaceFormat::defaultFormat()`, set explicitly (`src/app/opengl_check.cpp:42`) | **Yes.** `glGetIntegerv` reads the real version and profile. Below 4.5, or not core: error dialog, the application exits |
| 2 | Viewport context | the default format, through the viewport window's format | **Yes, again.** `Renderer::initialize()` reads the version and profile of the real context. If they fail, the 3D view is not set up and `glFailed` is emitted |

- **"4.5 core" means "4.5 core or newer".** Drivers usually return the newest version that
  still meets the request: on NVIDIA or recent Mesa the contexts are typically **4.6 core**.
  Both checks accept any version from 4.5 up.
- **The debug flag is the only difference between runs.** With `--gl-debug`, or in Debug
  builds, the format also has the `DebugContext` option. It is 4.5 core either way.

### Life cycle of the viewport context

The context belongs to the viewport, not to Qt: only the viewport creates and destroys it.
GPU object names belong to one context, so whenever the context or the window surface goes
away the renderer's objects go first, and are rebuilt afterwards.

```mermaid
stateDiagram-v2
    [*] --> NoContext
    NoContext --> Initialized: first exposeEvent, initializeGl, Renderer initialize
    Initialized --> Ready: loadResources, shaders built
    Initialized --> Failed: shader error, glFailed
    Ready --> Ready: UpdateRequest, renderNow, swapBuffers
    Ready --> Ready: reloadChangedShaders (Debug, every 1 s)
    Ready --> Released: context lost, or surface about to be destroyed, releaseGl
    Released --> Initialized: recreateContext, or next exposeEvent
    Ready --> [*]: Viewport destructor, releaseGl
```

- **Device lost.** `Viewport::makeCurrent()` checks `QOpenGLContext::isValid()` before each
  frame. With `ResetNotification` a GPU reset (or suspend/resume with the NVIDIA driver)
  makes it false; the viewport then calls `recreateContext()`: `releaseGl()`, a new
  `QOpenGLContext`, `initializeGl()` again (which emits `glReady` again).
- **Surface destroyed.** If the native window is destroyed (closed or re-parented), the
  `SurfaceAboutToBeDestroyed` platform-surface event arrives while the surface still exists:
  `releaseGl()` deletes the objects with the context current on it; the next exposure
  rebuilds them in the same context.
- `releaseGl()` makes the context current on the window, or on a temporary
  `QOffscreenSurface` when the window has no surface any more, then calls
  `Renderer::releaseResources()`, which destroys the `Impl` (all GL objects) and marks the
  renderer uninitialised.
- If a context disappeared **without** `releaseGl()`, `initialize()` deliberately leaks the
  old `Impl`. Deleting its names in the new context would delete whatever new objects happen
  to have the same numbers.
- `~Viewport` calls `releaseGl()`; the context is destroyed with the viewport.

**Signals never run inside a frame.** The simulation is advanced, and `statsUpdated()` sent,
from a queued call between frames (`scheduleFrame()`), so no slot runs while the context is
current. The integration test `SimulationSignalsAreNotSentWhileThe3dViewPaints` checks it.
With a `QOpenGLWidget` this mattered more: a widget repainting at once could make Qt's
composition context current in the middle of a frame (this crashed the NVIDIA driver).

## 6. GPU objects and ownership

`src/core/graphics/gl_objects.hpp` defines one move-only template that owns one object name
and deletes it with the right `glDelete*`:

```cpp
template <void (*Delete)(GLuint)> class Handle;   // id(), reset(), move-only
using Buffer      = Handle<&detail::deleteBuffer>;
using VertexArray = Handle<&detail::deleteVertexArray>;
using Texture     = Handle<&detail::deleteTexture>;
using Framebuffer = Handle<&detail::deleteFramebuffer>;
using Program     = Handle<&detail::deleteProgram>;
using Shader      = Handle<&detail::deleteShader>;
```

Factory functions create the objects with DSA and **immutable storage**:

| Factory | GL calls | Used for |
|---|---|---|
| `createBuffer(size, data, flags)` | `glCreateBuffers`, `glNamedBufferStorage` | UBOs, SSBOs, vertex and index buffers |
| `createVertexArray()` | `glCreateVertexArrays` | terrain, object and empty VAOs |
| `createTexture2D(fmt, w, h, levels)` | `glCreateTextures`, `glTextureStorage2D`, linear, clamp | LUTs, moon, resolved HDR |
| `createTexture2DMultisample(fmt, n, w, h)` | `glTextureStorage2DMultisample` | MSAA colour and depth |
| `createShadowArray(size, layers)` | `glTextureStorage3D` `DEPTH_COMPONENT32F`, compare mode `LEQUAL`, border 1 | shadow cascades |
| `createFramebuffer()` | `glCreateFramebuffers` | HDR, resolve and shadow FBOs |

Immutable storage means a size change (window resize, MSAA or shadow-size change) makes a
**new** object; the old one is released when the handle is reassigned. Buffers whose content
changes every frame are made with `GL_DYNAMIC_STORAGE_BIT` and updated with
`glNamedBufferSubData`. Mesh and chunk buffers get flags `0`: written once, never changed.

Everything lives in `Renderer::Impl` (`renderer.cpp:422`), so destroying `Impl` releases the
whole GPU state in one step.

## 7. Shaders

### Programs

`Renderer::loadResources()` (`renderer.cpp:598`) registers 15 programs in a `ShaderLibrary`
and builds them all; the first compile or link error stops the start-up with a message that
names the file and line.

| Program | Stages | Kind | Pass |
|---|---|---|---|
| `transmittance` | `transmittance.comp` | compute 8×8 | atmosphere LUT |
| `multiscatter` | `multiscatter.comp` | compute | atmosphere LUT |
| `skyview` | `skyview.comp` | compute 8×8 | sky-view LUT, every view |
| `sky_irradiance` | `sky_irradiance.comp` | compute 256 | ambient light into the exposure SSBO |
| `shadow_terrain` | `shadow_terrain.vert` + `shadow.frag` | raster, depth only | shadow cascades |
| `shadow_object` | `shadow_object.vert` + `shadow.frag` | raster, depth only | shadow cascades |
| `terrain` | `terrain.vert` + `terrain.frag` | raster | opaque |
| `object` | `object.vert` + `object.frag` | raster | opaque and translucent |
| `water` | `water.vert` + `water.frag` | raster, 4-vertex strip | opaque |
| `sky` | `fullscreen.vert` + `sky.frag` | full-screen triangle | background |
| `stars` | `stars.vert` + `stars.frag` | points from an SSBO | background, additive |
| `precipitation` | `precipitation.vert` + `precipitation.frag` | 6 vertices per particle | translucent |
| `histogram` | `histogram.comp` | compute 16×16 | metering |
| `tonemap` | `fullscreen.vert` + `tonemap.frag` | full-screen triangle | to the window |
| `exposure` | `exposure.comp` | compute 256 | metering |

### Include files

GLSL has no `#include`, so `loadShaderSource()` (`src/core/graphics/shader_source.cpp`)
expands it on the CPU. Every stage starts with `#version 450`; optional `#define`s are put
after it.

| Include file | Declares | Included by |
|---|---|---|
| `common.glsl` | `FrameUniforms` (UBO 0), `ExposureState` (SSBO 0), `luminance()`, noise | every stage except the shadow passes |
| `atmosphere.glsl` | `AtmosphereUniforms` (UBO 1), LUT samplers 0–2, transmittance, `skyLuminance()`, `aerialPerspective()` | the four LUT compute shaders, `sky.frag`, `stars.vert`, and every lit surface |
| `shadow.glsl` | `ShadowUniforms` (UBO 2), `sampler2DArrayShadow` 5, `shadowVisibility()` | `terrain.frag`, `object.frag`, `water.frag`, `precipitation.vert` |
| `weather.glsl` | `WeatherUniforms` (UBO 4), clouds, fog, `cloudShadow()`, `applyWeather()` | `sky.frag`, `stars.vert` and every lit surface |
| `lighting.glsl` | `LightUniforms` (UBO 3), spot lights, `surfaceIrradiance*()`, `finishSurface()` | `terrain.frag`, `object.frag`, `water.frag`, `precipitation.vert` |

"Every lit surface" means `terrain.frag`, `object.frag`, `water.frag` and
`precipitation.vert`. The order of inclusion is always `common`, `atmosphere`, `shadow`,
`weather`, `lighting`, because each file uses the ones before it.

- An include is expanded only once per stage (include guard by file name) and may not leave
  the shader directory.
- After each expansion the loader writes `#line <n> <file index>`. A driver error such as
  `0(12)` (NVIDIA), `0:12(5)` (Mesa) or `0:12` (AMD) is then turned back into
  `terrain.frag:12` or `lighting.glsl:40` by `mapShaderLog()`.
- `precipitation.vert` defines `DS_NO_FINISH_SURFACE` before its includes, so
  `lighting.glsl` leaves out the functions that use `gl_FragCoord`.

### Hot reload

In Debug builds `Viewport::renderScene()` calls `Renderer::reloadChangedShaders()` once per
second. `ShaderLibrary::reloadChanged()` compares each program's newest file time (includes
included) with the time of its last build, and rebuilds only those programs. If the new
version fails, the old program stays in use and the error goes to the log. A rebuilt program
also forces the atmosphere LUTs to be computed again.

### Uniform locations

Programs use explicit `layout(location = N)` for plain uniforms and `layout(binding = N)` for
blocks and samplers. The C++ side sets them with `glProgramUniform*` (DSA): no
`glGetUniformLocation`, no binding of a program just to set a value.

## 8. Coordinates and precision

World positions are `double` on the CPU (`glm::dvec3`). Terrains can be tens of kilometres
wide, and a `float` at 40 km has a step of about 4 mm, which makes the image shake. So
**everything sent to the GPU is relative to the camera**, with the subtraction done in
double:

```
 CPU (double)                                   GPU (float)
 ─────────────────────────────────────────      ───────────────────────────────
 chunk origin (412 345.25, 0, 87 120.5)  ┐
 camera       (412 300.00, 85.0, 87 100.0)├──►  u_chunkOrigin = (45.25, −85.0, 20.5)
                                          ┘
 item.position − camera  → model matrix column 3   (modelMatrix(), renderer.cpp)
 spot light position − camera                      (LightUniforms.posRange)
 cloud base/top − camera.y, drift − camera.xz      (WeatherUniforms)
 extent rectangle − camera                         (u_extentRel)
```

Consequences:

- `u_viewProj` contains only the rotation and projection; the camera is always at the
  origin. Vertex shaders compute `gl_Position = u_viewProj * vec4(rel, 1)`.
- Values that grow without bound are wrapped before conversion: animation time
  `fmod(t, 3600)`, the precipitation offset `fmod(offset, 24 m)`.
- The world axes are y up; x east and z south of the terrain origin (see
  [TERRAIN.md](TERRAIN.md)).

## 9. Reversed-Z depth

The scene uses **reversed-Z with an infinite far plane**:

| Setting | Value |
|---|---|
| Clip control | `glClipControl(GL_LOWER_LEFT, GL_ZERO_TO_ONE)` during the scene |
| Projection | `depth = near / −z_view`: 1 at the near plane, → 0 at infinity (`Camera::projection()`, `camera.cpp:65`) |
| Clear depth | 0 (far) |
| Depth test | `GL_GREATER` |
| Depth format | `GL_DEPTH_COMPONENT32F` |

```
 depth
 1.0 ┤█ near plane
     │ █
     │  ██
     │    ███                 Float values are densest near 0, which is where the
     │       █████            far distances land: precision stays roughly constant
     │            ████████    in relative terms from 0.1 m to the horizon.
 0.0 ┼─────────────────────█████████████████████████────► distance (∞)
```

With a float depth buffer this keeps precision across the whole range. The sky and the stars
are drawn at depth 0 (infinity), the sky with `GL_GEQUAL` so it fills only pixels where
nothing was drawn. After the scene the renderer sets the clip control back to
`GL_NEGATIVE_ONE_TO_ONE`, the default, which the tone map and the 2D overlay use. Shadow maps use
ordinary depth (`GL_LESS`, cleared to 1).

## 10. Bindings: uniform blocks, storage buffers, textures

Binding points are fixed. Every shader that includes a block uses the same binding, so the
buffers are bound once per view and stay bound for every pass.

```mermaid
flowchart LR
    subgraph UBO["Uniform buffers (std140)"]
        U0["0 FrameUniforms<br/>352 B"]
        U1["1 AtmosphereUniforms<br/>96 B"]
        U2["2 ShadowUniforms<br/>256 B"]
        U3["3 LightUniforms<br/>528 B"]
        U4["4 WeatherUniforms<br/>256 B"]
    end
    subgraph SSBO["Storage buffers (std430)"]
        S0["0 ExposureState<br/>exposure, EV100, irradiance,<br/>histogram[256]"]
        S1["1 Stars<br/>StarInstance[]"]
    end
    subgraph TEX["Texture units"]
        T0["0 transmittance LUT<br/>256x64 RGBA32F"]
        T1["1 multi-scattering LUT<br/>32x32 RGBA32F"]
        T2["2 sky-view LUT<br/>192x108 RGBA32F"]
        T3["3 Moon albedo<br/>R16F, mipmaps"]
        T4["4 resolved HDR<br/>RGBA16F"]
        T5["5 shadow map array<br/>DEPTH32F x3"]
        T6["6 orthophoto array<br/>SRGB8_ALPHA8"]
        T7["7 glyph atlas<br/>R8 signed distance"]
        T8["8 resolved overlay<br/>RGBA8, premultiplied"]
    end
    subgraph IMG["Image units (compute writes)"]
        I0["0 LUT being written"]
    end
```

Every UBO has a C++ mirror in `renderer.cpp` with a `static_assert` on its size, so a field
added on one side and not the other is caught at compile time. The GLSL side carries a comment
that names the C++ struct.

| Block | C++ mirror | Main fields | Written |
|---|---|---|---|
| `FrameUniforms` | `FrameUniforms` (`renderer.cpp:144`) | `viewProj`, `invViewProj`, `equatorialToWorld`, Sun and Moon direction/lux/colour/radius, viewport, camera height and altitude, `tan(fov/2)`, time, night-sky luminance, moon phase, star size, water level | every view |
| `AtmosphereUniforms` | `AtmosphereUniforms` | Rayleigh, Mie (from visibility), ozone, radii, ground albedo | when visibility changes by > 0.5 % |
| `ShadowUniforms` | `ShadowUniforms` | 3 light matrices, split distances, texel sizes, caster (Sun/Moon), view direction | every view |
| `LightUniforms` | `LightUniforms` | count, up to 8 spot lights: position+range, direction+cos outer, colour+cd, cos inner | every view |
| `WeatherUniforms` | `WeatherUniforms` | up to 3 cloud layers, sky factor, fog, wind, wetness/snow/lightning, precipitation | every view |
| `ExposureState` | `ExposureHeader` + 256 `uint` | pre-exposure, EV100, average luminance, sky and ground irradiance, histogram | by the GPU |
| `Stars` | `StarInstance[]` | direction + lux, colour + magnitude | when `starsVersion` changes |

## 11. Vertex formats

Vertex layouts are set once in `loadResources()` with `glVertexArrayAttribFormat` and binding
point 0. Each draw only swaps the buffer with `glVertexArrayVertexBuffer` (and
`glVertexArrayElementBuffer` for objects).

**`TerrainVertex`, 16 bytes** (`src/core/terrain/include/ds/terrain/chunk.hpp:94`):

```
 byte  0         4       6       8               12              16
       ┌─────────┬───────┬───────┬───────┬───────┬───┬───┬───┬───┐
       │ height  │   u   │   v   │  nx   │  nz   │ g │ r │ s │ w │
       │ float   │ u16   │ u16   │ snorm16 x 2   │ unorm8 x 4    │
       └─────────┴───────┴───────┴───────┴───────┴───┴───┴───┴───┘
 loc     0         1 (vec2, not normalised)  2 (octahedral)  3 grass rock sand snow
```

Only the height is stored. The vertex shader rebuilds x and z from the grid position:
`xz = u_chunkOrigin.xz + (u, v) * u_spacing`, clamped to the terrain extent. The normal is
octahedral-encoded and decoded in `terrain.vert`. All chunks share **one index buffer**
(`uint16`, built by `terrain::buildChunkIndices(gridSize)`) for the grid and the skirts:
the 4 × gridSize extra vertices hanging below the chunk edges, which hide cracks between
neighbouring chunks.

**`MeshVertex`, 44 bytes** (`src/core/graphics/include/ds/graphics/mesh.hpp:21`):

```
 byte  0              12             24                     40     44
       ┌──────────────┬──────────────┬──────────────────────┬──────┐
       │ position vec3│ normal vec3  │ colour vec4 (rgba)   │ emis │
       └──────────────┴──────────────┴──────────────────────┴──────┘
 loc     0              1              2                      3
```

Indices are `uint32`. Water, sky, tone map, overlay composite and precipitation have no
vertex buffer: they bind an empty VAO and compute positions from `gl_VertexID`.

**`Overlay::Vertex`, 20 bytes** (`src/core/graphics/include/ds/graphics/overlay.hpp`):

```
 byte  0              8              16              20
       ┌──────────────┬──────────────┬───┬───┬───┬───┐
       │ position vec2│ atlas texel  │ r │ g │ b │ a │
       │ overlay units│ vec2 (text)  │ unorm8 x 4    │
       └──────────────┴──────────────┴───┴───┴───┴───┘
 loc     0              1              2 (sRGB, straight alpha)
```

Overlay vertices are not indexed: each shape is a list of triangles, uploaded each frame into
one growing `GL_DYNAMIC_STORAGE_BIT` buffer.

## 12. One view, pass by pass

`Renderer::renderFrame(target, input)` draws the main view; `renderInset()` draws an inset.
Both call `renderView()` (`renderer.cpp:831`). This is the full order of GPU work for one
view.

```mermaid
flowchart LR
    subgraph S1["1 Uniforms"]
        direction TB
        A1["FrameUniforms to UBO 0<br/>bind UBO 0, 1, SSBO 0"] --> A2["LightUniforms<br/>to UBO 3"] --> A3["WeatherUniforms<br/>to UBO 4"]
    end
    subgraph S2["2 Atmosphere (compute)"]
        direction TB
        B1["transmittance +<br/>multiscatter<br/>if visibility changed"] --> B2["skyview.comp<br/>sky-view LUT"] --> B3["sky_irradiance.comp<br/>to SSBO 0"]
    end
    subgraph S3["3 Shadows x3"]
        direction TB
        C1["ShadowUniforms<br/>to UBO 2"] --> C2["per cascade:<br/>clear to 1,<br/>terrain chunks,<br/>opaque objects"]
    end
    subgraph S4["4 HDR scene"]
        direction TB
        D1["clear: black,<br/>depth 0"] --> D2["terrain chunks"] --> D3["opaque objects"] --> D4["water quad"] --> D5["sky triangle"] --> D6["stars"] --> D7["translucent<br/>objects"] --> D8["rain, snow"]
    end
    subgraph S5["5 Post"]
        direction TB
        E1["MSAA resolve<br/>(blit)"] --> E2["histogram.comp<br/>(main view)"] --> E3["tonemap.frag<br/>to the back buffer"] --> E4["exposure.comp<br/>(main view)"]
    end
    S1 --> S2 --> S3 --> S4 --> S5
```

The same order as a timeline of framebuffers:

```
 shadow FBOs 0..2        HDR scene FBO (MSAA)      resolve FBO     back buffer
 DEPTH32F array          RGBA16F + DEPTH32F        RGBA16F         RGBA8
 ┌──────────────┐        ┌───────────────────┐     ┌─────────┐     ┌─────────┐
 │ cascade 0    │        │ terrain, objects, │     │         │     │         │
 │ cascade 1    │ ─────► │ water, sky, stars,│ ──► │resolved │ ──► │tone-    │
 │ cascade 2    │        │ translucent, rain │     │         │     │mapped   │
 └──────────────┘        └───────────────────┘     └────┬────┘     └────▲────┘
        ▲                                               │               │
  compute: LUTs                              histogram ◄┘               │
                                                 │                      │
                                       exposure ◄┘──► SSBO 0 ───────────┘
                                                       (e_exposure)
```

## 13. Atmosphere look-up tables

The sky follows Hillaire (EGSR 2020) with Bruneton's transmittance parameterisation
(`assets/shaders/atmosphere.glsl`). Three LUTs are computed by compute shaders into
`RGBA32F` textures, written with `glBindImageTexture` on image unit 0 and then read as
textures.

```mermaid
flowchart LR
    VIS["weather.aerosolVisibilityM"] --> AU["atmosphereFor()<br/>Koschmieder: Mie = 3.912/V - Rayleigh"]
    AU --> UBO1[("UBO 1")]
    UBO1 --> TR["transmittance.comp<br/>256x64<br/>T(r, mu)"]
    TR -- "unit 0" --> MS["multiscatter.comp<br/>32x32<br/>Psi_ms(r, mu_s)"]
    TR -- "unit 0" --> SV
    MS -- "unit 1" --> SV["skyview.comp<br/>192x108<br/>L(azimuth, zenith)<br/>for this camera"]
    SV -- "unit 2" --> IR["sky_irradiance.comp<br/>16x16 hemisphere cells<br/>-> e_skyIrradiance"]
    SV -- "unit 2" --> USE["sky.frag, aerialPerspective,<br/>wet-ground reflections"]
    IR --> SS[("SSBO 0")]
    SS --> USE2["diffuse light of terrain,<br/>objects, water, snow"]
```

| LUT | Size | Recomputed | Cost |
|---|---|---|---|
| Transmittance | 256 × 64 | when visibility changes by more than 0.5 % + 1 m, or after a shader reload | 1 dispatch |
| Multiple scattering | 32 × 32 | with the transmittance | 1 dispatch (32 × 32 groups) |
| Sky view | 192 × 108, azimuth wraps (`GL_REPEAT`) | every view (Sun, Moon and camera height change) | 1 dispatch |
| Sky irradiance | 1 vec4 in SSBO 0 | every view | 1 group of 256, parallel reduction in shared memory |

## 14. Cascaded shadow maps

The **Sun** casts shadows while it is more than ~1° above the horizon (`direction.y > 0.02`);
otherwise the **Moon** does if it is up; otherwise there are no shadows.
`computeShadowCascades()` (`src/core/graphics/shadow_cascades.cpp`) builds 3 cascades.

```
  camera ──►  0 ─────── 25 m ────────── 120 m ─────────────────── 600 m
              │ cascade 0 │  cascade 1   │        cascade 2         │ no shadow
              └───────────┴──────────────┴──────────────────────────┘
               finest texels                     coarsest  (fades out over the last 10 %)
```

For each slice the CPU computes a bounding sphere, quantises its radius (so the texel size does
not change when the camera turns), and snaps its centre to whole texels in light space (so
shadow edges do not crawl when the camera moves). The result is an orthographic light matrix
from camera-relative position to light clip space.

GPU side:

| Item | Value |
|---|---|
| Texture | one `GL_TEXTURE_2D_ARRAY`, `DEPTH_COMPONENT32F`, 3 layers, 512–4096 texels (Settings, default 2048) |
| Framebuffers | one per layer, `glNamedFramebufferTextureLayer`, no colour buffer |
| State | `GL_LESS`, clear 1, `GL_DEPTH_CLAMP` (casters in front of the slice still cast), `glPolygonOffset(1.5, 2)`, no culling |
| Casters | terrain chunks whose box touches the cascade (`boxInCascade`), opaque objects with `castsShadow` |
| Sampling | `sampler2DArrayShadow` with `GL_COMPARE_REF_TO_TEXTURE`: hardware 2×2 compare, plus 3×3 PCF in `shadow.glsl` |
| Bias | normal offset (larger at grazing light) + depth bias of half a texel |

When shadows are off, a 1 × 1 lit map stays bound, so the shaders never sample an empty unit.

## 15. Terrain chunks and orthophoto textures

### Chunks

`TerrainStreamer::update()` gives the renderer a list of `shared_ptr<const ChunkMesh>`
built by worker threads ([TERRAIN.md](TERRAIN.md)). The renderer uploads each one the first
time it sees it, keyed by the mesh's address:

```mermaid
flowchart TB
    ST["TerrainStreamer::update()<br/>(GUI thread)"] -- "span of shared_ptr ChunkMesh" --> RV["renderView"]
    RV --> CULL{"frustum.intersects<br/>(box + skirt drop)?"}
    CULL -- no --> CNT["chunksCulled++"]
    CULL -- yes --> CF["chunkFor(mesh)"]
    CF --> MAP{"in chunks map?"}
    MAP -- no --> UP["createBuffer(vertices)<br/>immutable, flags 0"]
    MAP -- yes --> KEEP["lastFrame = frame"]
    UP --> KEEP
    KEEP --> DRAW["u_chunkOrigin, u_spacing, u_chunkSize<br/>ortho slots<br/>glVertexArrayVertexBuffer<br/>glDrawElements (shared u16 indices)"]
```

- The map holds a copy of the `shared_ptr`, so the address used as key cannot be reused while
  the GPU copy exists.
- Chunks and meshes not drawn for 240 frames (about 4 s at 60 Hz) are released by
  `evictChunks()`. The streamer's CPU cache can rebuild them.
- A change of grid size (mesh spacing) rebuilds the shared index buffer and drops every chunk.

### Orthophoto tiles

Aerial imagery is kept in **one** `GL_TEXTURE_2D_ARRAY` of `GL_SRGB8_ALPHA8` with mipmaps and
up to 8× anisotropic filtering (`src/core/graphics/ortho_textures.cpp`). Each chunk is
covered by 4 × 4 tiles. Every tile occupies one layer.

```mermaid
flowchart TB
    BF["beginFrame(streamer, frame)<br/>new streamer -> drop all layers"] --> PR["prepare(visible chunks)<br/>tiles over budget? -> levelBias++<br/>(use coarser tiles everywhere)"]
    PR --> SF["slotsFor(chunk) for each drawn chunk"]
    SF --> RES{"tile resident<br/>and up to date?"}
    RES -- yes --> SLOT["slot = (layer, 1, 0, 0)"]
    RES -- "no, uploads < 16 this frame" --> FREE{"free layer?"}
    FREE -- yes --> UPL["glTextureSubImage3D, every mip"]
    FREE -- "no: grow x2 up to budget / GL_MAX_ARRAY_TEXTURE_LAYERS" --> GROW["new array,<br/>glCopyImageSubData old layers"]
    FREE -- "no: full" --> LRU["evict least recently used tile<br/>not needed this frame"]
    GROW --> UPL
    LRU --> UPL
    UPL --> SLOT
    RES -- "no, upload limit reached" --> ANC["nearest resident ancestor tile<br/>slot = (layer, scale, offset)"]
    SLOT --> SH["u_orthoSlots[16] (location 6)<br/>texture unit 6"]
    ANC --> SH
```

`terrain.frag` reads the slot of the fragment's cell and samples with `textureGrad`, using
derivatives of the continuous chunk position, so mip selection has no seams at tile borders.
Imagery is premultiplied by its coverage and blended over the procedural materials, so the
edge of a dataset fades softly. The frame never waits for imagery: missing tiles show a
blurrier ancestor and sharpen over the next frames.

## 16. Objects, water, sky, stars and precipitation

| Pass | Geometry | Notable GPU details |
|---|---|---|
| **Objects** (`object.vert/.frag`) | indexed `MeshVertex` triangles from `DrawItem`s (vehicles, items, launch pad) | camera-relative model matrix (location 0), normal matrix (4), tint (7), emissive scale (8). Meshes are cached by address like chunks. Opaque meshes first, translucent ones (propeller discs) later with alpha blending |
| **Water** (`water.vert/.frag`) | 4-vertex `GL_TRIANGLE_STRIP`, no buffer | rectangle around the camera (`waterRadiusM`, default 40 km), clipped to the terrain unless the water goes beyond it; culling off so it is seen from below too |
| **Sky** (`fullscreen.vert` + `sky.frag`) | one triangle covering the screen, from `gl_VertexID` | `GL_GEQUAL`, no depth write: drawn only where depth is still 0. The view ray comes from `u_invViewProj`. Sky-view LUT, Sun disc with limb darkening, Moon disc with phase, Moon albedo texture and earthshine, night-sky airglow, then clouds and fog ray-marched |
| **Stars** (`stars.vert/.frag`) | `glDrawArrays(GL_POINTS, 0, starCount)`, star `gl_VertexID` reads SSBO 1 | `equatorialToWorld` rotates the catalogue to the sky of the date. Atmosphere, clouds, fog and the Moon disc dim or hide each star. `gl_PointSize` from settings, depth 0, additive blend `ONE, ONE` |
| **Precipitation** (`precipitation.vert/.frag`) | `6 × particles` vertices, no buffer | particle positions from a hash of `gl_VertexID / 6`, wrapped in a 24 m cube around the camera so drops stay fixed in the world. Rain is a streak along the drop's velocity relative to the camera over 1/30 s; snow is a round, fluttering flake |

All lit surfaces finish in `finishSurface()` (`lighting.glsl`): aerial perspective, then
clouds and fog between camera and surface, then multiplication by `e_exposure` (the
pre-exposure from SSBO 0), clamped to 60 000 to stay inside `RGBA16F`.

## 17. HDR targets, resolve, exposure and tone mapping

### Targets

`HdrTargets` (`renderer.cpp:393`) holds the offscreen targets of one view. There are two sets:
one for the main view and one shared by the insets (drawn one after the other). They are
rebuilt only when the size or the sample count changes.

```mermaid
flowchart LR
    subgraph MSAA["msaaSamples > 0 (default 4)"]
        SC["sceneColor<br/>RGBA16F x N samples"] --- SF["sceneFbo"]
        SD["sceneDepth<br/>DEPTH32F x N samples"] --- SF
        SF -- "glBlitNamedFramebuffer<br/>COLOR, NEAREST" --> RF["resolveFbo"]
        RF --- RT["resolved<br/>RGBA16F, NEAREST"]
    end
    subgraph NOMS["msaaSamples = 0"]
        SD2["sceneDepth DEPTH32F"] --- SF2["sceneFbo"]
        SF2 --- RT2["resolved RGBA16F<br/>(drawn directly)"]
    end
    RT --> U4["texture unit 4"]
    RT2 --> U4
```

The sample count is clamped to `GL_MAX_SAMPLES` and to 0, 2, 4 or 8 (Settings → Graphics).

### Metering and tone mapping

```mermaid
sequenceDiagram
    participant HDR as resolved HDR (unit 4)
    participant H as histogram.comp
    participant SS as SSBO 0 ExposureState
    participant T as tonemap.frag
    participant E as exposure.comp
    participant CPU as Viewport

    Note over HDR: colours already x e_exposure (frame n-1)
    HDR->>H: texelFetch, 16x16 groups
    H->>H: luminance / e_exposure -> log2 bin<br/>shared-memory histogram, atomicAdd
    H->>SS: atomicAdd e_histogram[256]
    HDR->>T: texelFetch at gl_FragCoord - offset
    SS->>T: e_exposure (for scotopic blend)
    T->>T: lens drops, white balance,<br/>mesopic blend, ACES, sRGB, dither
    T-->>CPU: written to the back buffer
    SS->>E: histogram (10 %..98 % average)
    E->>E: target EV100, adapt with tau 0.6 s / 2.5 s<br/>(manual, or reset to estimate)
    E->>SS: e_ev100, e_exposure, clear histogram
    SS-->>CPU: copied to a mapped host buffer every 0.5 s<br/>(readExposure, for the status bar)
```

Points to note:

- **Pre-exposure.** Shaders multiply their output by `e_exposure` before writing the HDR
  target, so bright and dark scenes both use the useful range of a 16-bit float. Tone mapping
  divides it back out only for the night-vision (scotopic) blend.
- **One frame behind.** The histogram of frame *n* sets the exposure used by frame *n + 1*.
  This avoids a GPU → CPU round trip; the exposure never leaves the GPU except for the slow
  status read-back.
- **Main view only.** Insets do not run the histogram or the exposure update; they reuse the
  main view's exposure.
- **sRGB.** `GL_FRAMEBUFFER_SRGB` is disabled: `tonemap.frag` encodes sRGB itself and adds
  ±0.5/255 of dither against banding.
- **The tone map writes to a rectangle.** `glViewport(view.x, glY, w, h)` with
  `glY = target.height − view.y − h`, because Qt rectangles count from the top and OpenGL from
  the bottom. `u_offset` (location 0) tells the shader where its rectangle starts.

## 18. Insets and the 2D overlay (HUD)

In chase mode two small views (top and behind) are drawn into the same back buffer after the
main view; then the 2D overlay goes over everything:

```
 ┌───────────────────────────────────────────────────────────────┐
 │ Window back buffer (default framebuffer)                      │
 │                                                               │
 │   main view: renderFrame(target, frame)                       │
 │                                    ┌──────────┐  ┌──────────┐ │
 │                                    │ top view │  │ behind   │ │
 │                                    │ inset    │  │ inset    │ │
 │                                    └──────────┘  └──────────┘ │
 │   renderInset(target, rect, frame with another camera)        │
 │                                                               │
 │   renderOverlay(target, overlay): HUD panels, compass,        │
 │   mission, markers, inset frames, map data attribution        │
 └───────────────────────────────────────────────────────────────┘
                         │ swapBuffers
                         ▼
                    window on screen
```

**Insets.** `Viewport::renderInsets()` copies the main `FrameInput`, sets `dtSeconds = 0` and
`resetExposure = false`, and changes only the camera. The renderer takes the camera's aspect
from the rectangle. Each inset can be hidden in the Settings tab ("Show top view", "Show
behind view"). Insets reuse the terrain chunks chosen for the main camera, and the inset HDR
target set.

**Building the overlay (CPU, no Qt).** `Viewport::drawOverlay()` empties its
`graphics::Overlay` and fills it with `ds::sim` functions (`src/core/sim/hud_overlay.cpp`):
`drawHud()` (vehicle cameras), `drawCompass()` (free camera), `drawMapMarker()` and
`drawInsetFrame()` (chase insets), `drawAttribution()`. Each call records **commands**, one per
shape or text run, with their triangles:

| Primitive | Tessellation |
|---|---|
| Filled polygon, rounded rectangle, ellipse | ear clipping (`triangulatePolygon()`), any simple polygon, either winding |
| Stroke (line, polyline, rectangle, ellipse outline) | one quad per segment, joints filled as bevel, miter or round wedges, square caps |
| Dashed line | one quad per dash (4 widths on, 2 off, square caps) |
| Text | one quad per glyph, from the glyph atlas; a halo command, then a fill command |

**Glyphs.** `GlyphAtlas` (`src/core/graphics/glyph_atlas.cpp`) opens the HUD font with
FreeType: B612 from `assets/fonts`, else DSEG14 Classic, else a system monospace font, plus
system fallback fonts for the characters it lacks (✓ ✗, thin spaces). A glyph is rasterised
on first use as a **signed distance field** (`FT_RENDER_MODE_SDF`, 48 px per em, spread
±10 px) and shelf-packed into one R8 atlas (512² texels, doubled when full). The renderer
uploads the atlas again whenever its `version()` changes, which only happens when a new
character appears. One atlas serves every text size: the field is scaled.

**Drawing it (GPU).** `Renderer::renderOverlay()` draws in two steps:

```mermaid
flowchart TB
    V["Overlay vertices, one upload<br/>glyph atlas, uploaded if changed"] --> D
    D["Overlay target: RGBA8, 4x MSAA, depth-stencil<br/>for each command:<br/>shape: stencil NOTEQUAL ref, then REPLACE<br/>text: halo or glyphs from the distance field"]
    D -- "blit (resolve)" --> RES["Resolved RGBA8<br/>premultiplied alpha"]
    RES -- "overlay_composite.frag<br/>blend ONE, ONE_MINUS_SRC_ALPHA" --> BB[("Back buffer")]
```

1. **Into the overlay target.** Cleared to transparent; blending `ONE, ONE_MINUS_SRC_ALPHA`
   (premultiplied). Each **shape** command gets its own stencil reference: a sample is drawn
   only if it does not hold that value yet, then takes it. Triangles of one shape that
   overlap (the joints of a stroke, a ring's inner edge) are therefore blended **once**: a
   translucent line has no darker joints, as with `QPainter`. Anti-aliasing comes from the 4
   samples. **Text** commands sample the glyph field: distance in device pixels
   `d = (field − 0.5) · scale + offset`, coverage `clamp(d + 0.5, 0, 1)`. The halo command
   uses `offset = (outline + thicken) / 2`, the glyph command `offset = thicken / 2`, which
   reproduces `QPainter` stroking the glyph outline with a pen of that width. Commands may
   carry a clip rectangle (scissor): the map marker is clipped to the top inset.
2. **Over the frame.** The multisampled target is resolved by a blit, then a full-screen
   triangle blends it over the target with premultiplied alpha.

Colours are 8-bit sRGB values blended as stored (no `FRAMEBUFFER_SRGB`), as `QPainter` did, so
the HUD looks the same. The inset frame's light line is snapped to whole device pixels.

After the overlay the renderer leaves a neutral state: program 0, VAO 0, blending, stencil and
scissor tests off. Then the viewport swaps the buffers and schedules the next frame.

## 19. GPU state per pass

| Pass | Framebuffer | Viewport | Depth test / func / write | Cull | Blend | Other |
|---|---|---|---|---|---|---|
| LUTs, sky irradiance | — | — | — | — | — | compute |
| Shadow cascade *i* | shadow FBO *i* | shadow size² | on / `LESS` / yes, clear 1 | off | off | `DEPTH_CLAMP`, polygon offset 1.5, 2; `ZERO_TO_ONE` |
| Terrain, opaque objects | HDR scene | view size | on / `GREATER` / yes, clear 0 | back, CCW | off | `ZERO_TO_ONE`, `MULTISAMPLE` |
| Water | HDR scene | view size | on / `GREATER` / yes | **off** | off | empty VAO |
| Sky | HDR scene | view size | on / `GEQUAL` / **no** | off | off | full-screen triangle |
| Stars | HDR scene | view size | on / `GEQUAL` / no | off | `ONE, ONE` | `PROGRAM_POINT_SIZE` |
| Translucent objects | HDR scene | view size | on / `GREATER` / no | off | `SRC_ALPHA, ONE_MINUS_SRC_ALPHA` | |
| Precipitation | HDR scene | view size | on / `GREATER` / no | off | alpha | empty VAO |
| Resolve | scene → resolve | — | — | — | — | blit |
| Histogram | — | — | — | — | — | compute |
| Tone map | back buffer | view rectangle | **off** | off | off | `FRAMEBUFFER_SRGB` off; `NEGATIVE_ONE_TO_ONE` |
| Exposure | — | — | — | — | — | compute |
| Overlay shapes and text | overlay FBO (4× MSAA) | window size | off | off | `ONE, ONE_MINUS_SRC_ALPHA` | stencil once per shape; scissor per command |
| Overlay resolve | overlay → resolved | — | — | — | — | blit |
| Overlay composite | back buffer | window size | off | off | `ONE, ONE_MINUS_SRC_ALPHA` | full-screen triangle |

## 20. Synchronisation and memory barriers

OpenGL orders draw calls by itself, but writes made by compute shaders through images or
storage buffers need an explicit `glMemoryBarrier` before something else reads them.

| After | Barrier | So that |
|---|---|---|
| `transmittance.comp`, `multiscatter.comp` (image writes) | `TEXTURE_FETCH` \| `SHADER_IMAGE_ACCESS` | the next LUT and later passes sample complete data |
| `skyview.comp` | `TEXTURE_FETCH` | `sky_irradiance`, sky and surfaces read the LUT |
| `sky_irradiance.comp` (SSBO write) | `SHADER_STORAGE` | fragment shaders read `e_skyIrradiance` |
| MSAA blit | `TEXTURE_FETCH` \| `FRAMEBUFFER` | the histogram and tone map read the resolved image |
| `histogram.comp` | `SHADER_STORAGE` | `exposure.comp` reads complete bins |
| before and after `exposure.comp` | `SHADER_STORAGE` | the next frame's shaders read the new `e_exposure` |
| overlay resolve blit | `TEXTURE_FETCH` \| `FRAMEBUFFER` | the composite reads the resolved overlay |

The CPU never waits for the GPU during a normal frame. The only synchronising calls are
`readPixels()`, used only by tests and `Viewport::grabFramebuffer()`, and `readExposure()`,
made every 0.5 s to show the EV100 in the interface. `readExposure()` copies the header of
SSBO 0 into a small buffer in host memory (`GL_CLIENT_STORAGE_BIT`, persistently mapped),
waits on a fence and reads the mapping. Reading the SSBO directly with
`glGetNamedBufferSubData` would make the NVIDIA driver move it out of video memory (a "Buffer
performance warning" in the debug log).
Buffer swaps are paced by V-Sync: after `swapBuffers()` the viewport queues the next
simulation step and `requestUpdate()`; the next frame is drawn on the `UpdateRequest` event
(FRAME_PIPELINE §4).

## 21. Caches, eviction and GPU memory

| Resource | Size | Lifetime |
|---|---|---|
| HDR targets (main) | width × height × (8 B colour + 4 B depth) × samples + 8 B resolved | until the size or MSAA changes |
| HDR targets (insets) | the same, at inset size | idem |
| Shadow map | 3 × size² × 4 B (2048² → 48 MB) | until the size changes |
| Atmosphere LUTs | ≈ 0.6 MB | whole session |
| Terrain chunk buffers | 16 B × vertices per chunk | 240 frames after last use |
| Mesh buffers | 44 B × vertices + 4 B × indices | 240 frames after last use |
| Orthophoto array | up to the budget (Settings, default 1 GB) and `GL_MAX_ARRAY_TEXTURE_LAYERS` | grows by doubling; least recently used tiles reused |
| Stars SSBO | 32 B × stars | replaced when the star list changes (24 h of simulated time) |
| Overlay target | width × height × (4 B colour + 4 B depth-stencil) × 4 samples + 4 B resolved | until the window size changes |
| Overlay vertex buffer | 20 B × vertices, at least 64 kB, doubled when needed | whole session |
| Glyph atlas | 512² B (256 kB), doubled when full, at most 4096² | whole session; re-uploaded when a new glyph is added |

A memory budget smaller than the visible tiles makes the frame use coarser tiles for every
chunk (`levelBias`), rather than leaving holes.

## 22. Debugging, statistics and tests

- **Debug output.** Start with `--gl-debug` (or use a Debug build). The context is created
  with the debug flag, and `Renderer::initialize()` installs a `GL_KHR_debug` callback with
  synchronous output. Driver messages go to the application log at a level that follows their
  severity: high → error, medium → warn, low → debug, notification → trace.
- **Shader errors.** Reported with the source file and line, include files included
  (section 7). At start-up they appear in a dialog; during hot reload, in the log.
- **Framebuffer checks.** HDR and shadow framebuffers are checked with
  `glCheckNamedFramebufferStatus`; an incomplete one is logged.
- **Frame statistics.** `Renderer::lastStats()` returns a `FrameStats`: draw and dispatch
  calls, chunks drawn and culled, objects, shadow cascades, spot lights, precipitation
  particles, triangles, resident chunks, orthophoto tiles, bytes and uploads. The status bar
  shows the frame rate and chunk counts from them (`MainWindow`, `statsUpdated`).
- **Tests.**
  - `tests/unit/renderer_test.cpp`: the renderer without a context (requires 4.5, starts
    uninitialised, a null loader is an error).
  - `tests/unit/overlay_test.cpp`: without a context: UTF-8, triangulation, shape commands,
    glyph atlas (metrics, growth, fallback fonts), text alignment and eliding, HUD layout.
  - `tests/integration/opengl_test.cpp`: on a real 4.5 core context (skipped if none), the
    early check agrees with the renderer, the renderer initialises and clears a target, and
    the main window's viewport becomes ready, draws the drone, the HUD, the inset frames and
    mission items (read back with `Viewport::grabFramebuffer()`), receives keys while the main
    window's shortcuts still work, and survives `recreateContext()`.
  - `tests/integration/hud_overlay_test.cpp`: the HUD drawn by `renderOverlay()` into an
    offscreen framebuffer (weather line, position panel plate, ground gauges), and a
    translucent self-crossing stroke blended only once.
  - `tests/integration/scene_render_test.cpp`: every shader compiles, and noon, sunset,
    full-moon and moonless scenes have the expected image properties. Property checks are
    used instead of golden images, which differ between drivers.
- **External tools.** RenderDoc or `apitrace` can capture a frame; every pass is a separate,
  recognisable group of draws in the order of section 12.

## 23. Source map

| Topic | File |
|---|---|
| Surface format, early check | `src/app/main.cpp`, `src/app/opengl_check.cpp` |
| Viewport window, context life cycle, frame scheduling, insets, overlay | `src/app/viewport.cpp`, `src/app/include/ds/app/viewport.hpp` |
| Embedding the viewport window | `MainWindow::createViewport()`, `src/app/main_window.cpp` |
| HUD layout (Qt-free) | `src/core/sim/hud_overlay.cpp` |
| 2D overlay: shapes, text, triangulation | `src/core/graphics/overlay.cpp` |
| Glyph atlas (FreeType SDF) | `src/core/graphics/glyph_atlas.cpp` |
| Overlay pass, read-back | `Renderer::renderOverlay()`, `Renderer::readPixels()` in `src/core/graphics/renderer.cpp` |
| Renderer interface, `FrameInput`, settings, statistics | `src/core/graphics/include/ds/graphics/renderer.hpp` |
| Renderer implementation, UBO mirrors, passes | `src/core/graphics/renderer.cpp` |
| RAII GL handles | `src/core/graphics/gl_objects.hpp` |
| Programs, hot reload | `src/core/graphics/shader_library.hpp`, `.cpp` |
| `#include` expansion, error-log mapping | `src/core/graphics/shader_source.cpp` |
| Orthophoto texture array | `src/core/graphics/ortho_textures.hpp`, `.cpp` |
| Shadow cascades | `src/core/graphics/shadow_cascades.cpp` |
| Camera, reversed-Z projection, frustum | `src/core/graphics/camera.cpp` |
| Exposure formulas (CPU copy), white balance | `src/core/graphics/exposure.cpp` |
| Sky state, stars | `src/core/graphics/sky_model.cpp` |
| Weather to GPU form | `src/core/graphics/weather_view.cpp` |
| Mesh formats, loading (glTF, OBJ) | `src/core/graphics/mesh.cpp`, `mesh_loader.cpp` |
| Terrain vertex and chunk | `src/core/terrain/include/ds/terrain/chunk.hpp` |
| GLSL | `assets/shaders/` |
| glad loader | `third_party/glad` |
