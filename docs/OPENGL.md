# OpenGL in Drone Simulator

| Field            | Value |
|------------------|-------|
| Document         | OpenGL in Drone Simulator — technical reference |
| Document version | 1.1 |
| Software version | Drone Simulator 0.5.0, `main` branch at commit `486b603` |
| Date             | 2026-12-02 |
| Author           | Juan Maria Gomez Lopez |
| License          | MIT — Copyright (c) 2026 Juan Maria Gomez Lopez (see [`LICENSE`](../LICENSE)) |
| Translations     | Spanish: [OPENGL_es.md](OPENGL_es.md) ([PDF](OPENGL_es.pdf)) |

**History.** 1.0 (2026-12-01): the single OpenGL context and the HUD drawn by the renderer.
1.1 (2026-12-02): reviewed against the code, more precise values throughout, acronyms annex,
Spanish translation.

How the application uses OpenGL: how the context is created and checked, how Qt and the
Qt-free renderer share it, which GPU objects exist and who owns them, how shaders are built,
and what every pass of a frame does on the GPU, binding by binding.

The description matches the `main` branch after version 0.5.0 (commit `486b603`, December
2026): one OpenGL context, owned by the 3D view's own window, with the HUD drawn by the
renderer. File references are relative to the repository root. Line numbers (`file:line`)
are those of that commit; they drift as the code changes, so the function named next to them
is the reliable reference. [FRAME_PIPELINE.md](FRAME_PIPELINE.md) explains the whole frame
(threads, simulation, snapshots, cameras). This document goes one level deeper, into the
OpenGL side only.

Units used throughout: B (bytes), kB = 1000 B, KiB = 1024 B, MB = 10⁶ B, MiB = 2²⁰ B; sizes
in pixels are device pixels unless said otherwise.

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

[Annex A. Acronyms and abbreviations](#annex-a-acronyms-and-abbreviations)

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
        +isInitialized() bool
        +hasResources() bool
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
        Buffer exposureSsbo, exposureReadback, starsSsbo
        Buffer chunkIndices
        VertexArray emptyVao, terrainVao, objectVao, overlayVao
        Texture transmittance, multiScatter, skyView, moonAlbedo, shadowMap
        Framebuffer shadowFbos[3]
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
The version is read with `glGetIntegerv(GL_MAJOR_VERSION / GL_MINOR_VERSION)`, the profile
with `GL_CONTEXT_PROFILE_MASK` and the debug flag with `GL_CONTEXT_FLAGS`. The result is a
`GlInfo` (major, minor, version string, vendor, renderer, core, debug), shown in the status
bar through `Viewport::glReady` as `OpenGL <major>.<minor> — <renderer>`. The required
version lives in one place, `Renderer::kRequiredMajor` / `kRequiredMinor`
(`renderer.hpp`), which `main.cpp` and the probe also use.

`loadResources()` (shaders, buffers, LUT textures, the Moon albedo map
`assets/sky/moon_albedo.pgm`) runs only when the viewport has a scene; a viewport without one
only clears its window (`Renderer::renderFrame(target)`).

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

| Factory | GL calls and default state | Used for |
|---|---|---|
| `createBuffer(size, data, flags)` | `glCreateBuffers`, `glNamedBufferStorage` | UBOs, SSBOs, vertex and index buffers |
| `createVertexArray()` | `glCreateVertexArrays` | terrain, object, overlay and empty VAOs |
| `createTexture2D(fmt, w, h, levels = 1)` | `glCreateTextures`, `glTextureStorage2D`; min filter `LINEAR` (`LINEAR_MIPMAP_LINEAR` if `levels > 1`), mag `LINEAR`, wrap `CLAMP_TO_EDGE` | LUTs, Moon albedo, resolved HDR and overlay, glyph atlas, non-MSAA depth |
| `createTexture2DMultisample(fmt, n, w, h)` | `glTextureStorage2DMultisample`, fixed sample locations | MSAA colour, depth and depth-stencil |
| `createShadowArray(size, layers)` | `glTextureStorage3D` `DEPTH_COMPONENT32F`, 1 level; filter `LINEAR` (hardware 2×2 compare), wrap `CLAMP_TO_BORDER` with border 1 (lit), `COMPARE_REF_TO_TEXTURE`, `LEQUAL` | shadow cascades |
| `createFramebuffer()` | `glCreateFramebuffers` | HDR, resolve, shadow and overlay FBOs |

The orthophoto array is the one texture made outside these factories
(`OrthoTextures::grow()`, section 15), because it needs a mip chain on an array and
anisotropic filtering.

Immutable storage means a size change (window resize, MSAA or shadow-size change) makes a
**new** object; the old one is released when the handle is reassigned. The buffers fall into
three groups by their storage flags:

| Flags | Buffers | Updated with |
|---|---|---|
| `GL_DYNAMIC_STORAGE_BIT` | the five UBOs, the exposure SSBO, the overlay vertex buffer | `glNamedBufferSubData` |
| `0` (contents fixed at creation) | chunk vertices, the shared chunk index buffer, mesh vertices and indices, the stars SSBO | never; replaced by a new buffer when the data changes |
| `MAP_READ \| MAP_PERSISTENT \| MAP_COHERENT \| CLIENT_STORAGE` | `exposureReadback` (48 B, mapped once for good) | `glCopyNamedBufferSubData` from the exposure SSBO (section 20) |

Everything lives in `Renderer::Impl` (`renderer.cpp:470`), so destroying `Impl` releases the
whole GPU state in one step. `loadResources()` destroys the previous `Impl` **before** it
creates the new one: the new objects may then reuse the old names, and no wrapper ever deletes
a name that another wrapper owns.

## 7. Shaders

### Programs

`Renderer::loadResources()` (`renderer.cpp:693`) registers **17 programs** in a
`ShaderLibrary` and builds them all, in the order below (the order of the `ProgramId` enum in
`renderer.cpp`). The first compile or link error stops the start-up: a compile error names the
file and line (see *Include files*); a link error names the program and quotes the driver's
log as it is.

| Program | Stages | Kind (work-group size) | Dispatch or draw | Pass |
|---|---|---|---|---|
| `transmittance` | `transmittance.comp` | compute 8×8 | 32 × 8 groups | atmosphere LUT |
| `multiscatter` | `multiscatter.comp` | compute 64 (one group per texel, its 64 threads share the directions) | 32 × 32 groups | atmosphere LUT |
| `skyview` | `skyview.comp` | compute 8×8 | 24 × 14 groups | sky-view LUT, every view |
| `sky_irradiance` | `sky_irradiance.comp` | compute 256 | 1 group | ambient light into the exposure SSBO |
| `sky` | `fullscreen.vert` + `sky.frag` | full-screen triangle | 3 vertices | background |
| `stars` | `stars.vert` + `stars.frag` | points from an SSBO | `starCount` points | background, additive |
| `terrain` | `terrain.vert` + `terrain.frag` | raster, indexed `uint16` | one draw per chunk | opaque |
| `water` | `water.vert` + `water.frag` | raster, 4-vertex strip | 4 vertices | opaque |
| `object` | `object.vert` + `object.frag` | raster, indexed `uint32` | one draw per item | opaque and translucent |
| `shadow_terrain` | `shadow_terrain.vert` + `shadow.frag` | raster, depth only | one draw per chunk and cascade | shadow cascades |
| `shadow_object` | `shadow_object.vert` + `shadow.frag` | raster, depth only | one draw per item and cascade | shadow cascades |
| `precipitation` | `precipitation.vert` + `precipitation.frag` | 6 vertices per particle | `6 × particles` | translucent |
| `histogram` | `histogram.comp` | compute 16×16 | ⌈w/16⌉ × ⌈h/16⌉ groups | metering (main view) |
| `exposure` | `exposure.comp` | compute 256 | 1 group | metering (main view) |
| `tonemap` | `fullscreen.vert` + `tonemap.frag` | full-screen triangle | 3 vertices | to the target |
| `overlay` | `overlay.vert` + `overlay.frag` | raster, non-indexed triangles | one draw per command | 2D overlay |
| `overlay_composite` | `fullscreen.vert` + `overlay_composite.frag` | full-screen triangle | 3 vertices | 2D overlay over the target |

`fullscreen.vert` makes the triangle from `gl_VertexID` alone (vertices (−1, −1), (3, −1),
(−1, 3), depth 0) and passes the normalised device position as `v_ndc`.

### Include files

GLSL has no `#include`, so `loadShaderSource()` (`src/core/graphics/shader_source.cpp`)
expands it on the CPU. Every stage starts with `#version 450`; optional `#define`s are put
after it.

| Include file | Declares | Included by |
|---|---|---|
| `common.glsl` | `FrameUniforms` (UBO 0), `ExposureState` (SSBO 0), `PI`, `luminance()` (Rec. 709 weights), `hash12()`, `valueNoise()`, `interleavedGradientNoise()` | every compute shader, and every raster stage except the eight that need none: `shadow_terrain.vert`, `shadow_object.vert`, `shadow.frag`, `precipitation.frag`, `fullscreen.vert`, `overlay.vert`, `overlay.frag`, `overlay_composite.frag` |
| `atmosphere.glsl` | `AtmosphereUniforms` (UBO 1), LUT samplers 0–2, transmittance, `skyLuminance()`, `aerialPerspective()` | the four LUT compute shaders, `sky.frag`, `stars.vert`, and every lit surface |
| `shadow.glsl` | `ShadowUniforms` (UBO 2), `sampler2DArrayShadow` 5, `shadowVisibility()` | `terrain.frag`, `object.frag`, `water.frag`, `precipitation.vert` |
| `weather.glsl` | `WeatherUniforms` (UBO 4), clouds, fog, `cloudShadow()`, `applyWeather()` | `sky.frag`, `stars.vert` and every lit surface |
| `lighting.glsl` | `LightUniforms` (UBO 3), spot lights, `surfaceIrradiance*()`, `finishSurface()` | `terrain.frag`, `object.frag`, `water.frag`, `precipitation.vert` |

"Every lit surface" means `terrain.frag`, `object.frag`, `water.frag` and
`precipitation.vert`. The order of inclusion is always `common`, `atmosphere`, `shadow`,
`weather`, `lighting`, because each file uses the ones before it.

- The directive must match `#include "file"` alone on its line. An include is expanded only
  once per stage (include guard by relative path), may be nested at most 16 deep, and may not
  leave the shader directory (`../` is rejected).
- The first directive of a stage must be `#version`; only blank lines and `//` comments may
  come before it. `loadShaderSource()` can insert `#define`s right after `#version`, but the
  `ShaderLibrary` passes none today: stages set their own `#define`s in the source.
- File index 0 is the stage itself; every included file gets the next index in the order it is
  first met. The loader writes `#line 1 <index>` at the start of each included file and
  `#line <n + 1> <parent index>` after it, so every line keeps its own file and number. A
  driver error such as `0(12)` (NVIDIA), `0:12(5)` (Mesa) or `ERROR: 0:12:` (AMD) is then
  turned back into `terrain.frag:12` or `lighting.glsl:40` by `mapShaderLog()`
  (`shader_source.cpp`).
- `precipitation.vert` defines `DS_NO_FINISH_SURFACE` before its includes, so
  `lighting.glsl` leaves out the functions that use `gl_FragCoord`.

### Hot reload

In Debug builds (`NDEBUG` not defined) `Viewport::renderScene()` calls
`Renderer::reloadChangedShaders()` when more than 1000 ms have passed since the last check.
`ShaderLibrary::reloadChanged()` compares each program's newest file time (includes
included) with the time of its last build, and rebuilds only those programs. If a rebuild
fails, the old program stays in use, the error goes to the log, the scan stops for this
check, and that program is not tried again until one of its files changes again. Any rebuilt
program forces the atmosphere LUTs to be computed again (`atmosphereVisibility` is reset),
whichever program it was. Release builds never reload.

### Uniform locations

Programs use explicit `layout(location = N)` for plain uniforms and `layout(binding = N)` for
blocks and samplers. The C++ side sets them with `glProgramUniform*` (DSA): no
`glGetUniformLocation`, no binding of a program just to set a value. Locations are per
program; two stages of one program that use the same location must declare the same
uniform.

| Program | Location → uniform (set by `renderer.cpp`) |
|---|---|
| `terrain` | 0 `u_chunkOrigin` vec3 · 1 `u_spacing` · 2 `u_extentRel` vec4 · 3 `u_cameraPos` vec3 (frag) · 4 `u_chunkSize` · 5 `u_orthoOn` int (frag) · 6 `u_orthoSlots[16]` vec4 (frag) |
| `shadow_terrain` | 0 `u_chunkOrigin` · 1 `u_spacing` · 2 `u_extentRel` · 5 `u_lightClip` mat4 |
| `object` | 0 `u_model` mat4 · 4 `u_normal` mat3 · 7 `u_tint` vec4 (frag) · 8 `u_emissiveScale` (frag) |
| `shadow_object` | 0 `u_model` · 5 `u_lightClip` |
| `water` | 0 `u_rectRel` vec4 · 3 `u_cameraPos` vec3 (frag) |
| `exposure` | 0 `u_dt` · 1 `u_manual` int · 2 `u_manualEv` · 3 `u_compensation` · 4 `u_reset` int · 5 `u_resetEv` |
| `tonemap` | 0 `u_offset` ivec2 · 1 `u_whiteBalance` mat3 · 2 `u_lens` vec2 (wetness, time) |
| `overlay` | 0 `u_size` vec2 (vert) · 1 `u_atlasSize` · 2 `u_text` int · 3 `u_distance` vec2 |
| others | none: everything comes from the uniform blocks |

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
  `fmod(t, 3600)` (in `FrameUniforms.misc.x`, the tone map's `u_lens.y` and
  `WeatherUniforms.precipOffset.w`), the precipitation offset `fmod(offset, 24 m)`
  (`kPrecipitationBoxM`).
- **One deliberate exception:** `terrain.frag` and `water.frag` receive the absolute camera
  position as a float `u_cameraPos` (location 3). They use it only to seed detail noise, where
  a few millimetres of error cannot be seen; positions, normals and depth never depend on it.
- The terrain extent is sent as a camera-relative rectangle `u_extentRel`; an unbounded
  terrain sends ±10⁹ m.
- The world axes are y up; x east and z south of the terrain origin (see
  [TERRAIN.md](TERRAIN.md)).

## 9. Reversed-Z depth

The scene uses **reversed-Z with an infinite far plane**:

| Setting | Value |
|---|---|
| Clip control | `glClipControl(GL_LOWER_LEFT, GL_ZERO_TO_ONE)` during the shadow and scene passes |
| Projection | `depth = near / −z_view`: 1 at the near plane, → 0 at infinity (`Camera::projection()`, `camera.cpp:65`); matrix elements `p[3][2] = near`, `p[2][3] = −1` |
| Near plane | `Camera::nearM`, default 0.1 m; vertical field of view default 60° |
| Clear depth | 0 (far) |
| Depth test | `GL_GREATER` |
| Depth format | `GL_DEPTH_COMPONENT32F` |
| Frustum culling | 5 planes (left, right, bottom, top, near) from `u_viewProj`; there is no far plane (`Frustum`, `camera.cpp`) |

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
`GL_NEGATIVE_ONE_TO_ONE`, the default, which the tone map and the 2D overlay use (neither
tests depth). Shadow maps use ordinary depth (`GL_LESS`, cleared to 1), also with
`ZERO_TO_ONE`, so a light-space depth of 0 is the light side of the cascade. The clear-only
`Renderer::renderFrame(target)` (no resources loaded) also clears depth to 0.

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
        S0["0 ExposureState, 1072 B<br/>exposure, EV100, irradiance,<br/>histogram[256]"]
        S1["1 Stars<br/>StarInstance[], 32 B each"]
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

Every block has a C++ mirror in `renderer.cpp` (stars: `sky_model.hpp`). `FrameUniforms`,
`ShadowUniforms`, `LightUniforms`, `WeatherUniforms` and `StarInstance` carry a
`static_assert` on their size, so a field added on one side and not the other is caught at
compile time; `AtmosphereUniforms` (six `vec4`) and `ExposureHeader` have none. Every member of
a UBO is a `vec4`, a `mat4` or an array of them, so the std140 and C++ layouts agree without
any padding rule coming into play. The GLSL side carries a comment that names the C++
struct.

| Block | C++ mirror | Main fields | Written |
|---|---|---|---|
| `FrameUniforms` (352 B) | `FrameUniforms` (`renderer.cpp:144`) | `viewProj`, `invViewProj`, `equatorialToWorld`; Sun and Moon direction + lux, colour + angular radius; Moon → Sun direction + disc luminance; Moon north; `viewport` (w, h, 1/w, 1/h); `camera` (world y, altitude AMSL in km, origin altitude in m, `tan(fovY/2)`); `misc` (time, night-sky luminance, Moon illuminated fraction, star size in px); `water` (level, enabled) | every view |
| `AtmosphereUniforms` (96 B) | `AtmosphereUniforms` | Rayleigh, Mie scattering and extinction (from visibility), ozone, radii, ground albedo (see section 13) | when visibility changes by more than 0.5 % + 1 m; bound to 1 every view |
| `ShadowUniforms` (256 B) | `ShadowUniforms` | 3 light matrices; `far` (xyz: cascade ends in m, w: 1 if enabled); `texel` (xyz: texel size in m, w: caster 0 = Sun, 1 = Moon); `forward` (camera view direction); `depthRange` (xyz: depth range of each cascade in m, at least 1) | every view |
| `LightUniforms` (528 B) | `LightUniforms` | `count.x`; up to `kMaxSpotLights` = 8 spot lights: position − camera + range, direction + cos outer, linear colour + intensity in cd, cos inner | every view |
| `WeatherUniforms` (256 B) | `WeatherUniforms` | 3 cloud layers (base/top − camera y, extinction, cover; noise offset, frequency, threshold; softness, type); light (sky factor, beam/diffuse, clear fraction, layer count); fog (top − camera y, extinction, visibility); wind (direction xz, speed); surface (wetness, snow depth, lightning lux); precipitation (type 0–4, rate mm/h, box size, particles; offset + time; velocity relative to the camera + shutter 1/30 s) | every view |
| `ExposureState` (48 B + 1 KiB) | `ExposureHeader` + 256 `uint` | `e_exposure` (pre-exposure), `e_ev100`, `e_avgLuminance`, pad, `e_skyIrradiance` (vec4), `e_groundIrradiance` (vec4), `e_histogram[256]` | by the GPU: `sky_irradiance.comp`, `histogram.comp`, `exposure.comp`. Initialised at load to EV100 = 12 |
| `Stars` | `StarInstance[]` (`sky_model.hpp`) | apparent equatorial direction + illuminance in lux, linear colour + visual magnitude | when `starsVersion` changes (new buffer) |

`e_groundIrradiance` is declared but no shader writes or reads it today; it stays 0.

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

With *n* = `gridSize` (default 129):

| Quantity | Formula | n = 129 |
|---|---|---|
| Vertices per chunk | n² + 4n | 17 157 (274 512 B) |
| Indices (shared) | 6 (n − 1)² + 24 (n − 1) | 101 376 (202 752 B) |
| Triangles per chunk draw | indices / 3 | 33 792 |

`uint16` indices limit the grid to n² + 4n ≤ 65 536, that is n ≤ 254. The index buffer is
rebuilt, and the GPU copy of every chunk dropped, when `gridSize` changes
(`ensureChunkIndices()`).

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
one growing `GL_DYNAMIC_STORAGE_BIT` buffer. Positions are in overlay units (logical, Qt
pixels); `overlay.vert` turns them into clip space with `u_size`, so the device pixel ratio
never reaches the vertex data.

| VAO | Attributes (location: count × type, normalised?, offset) | Stride |
|---|---|---|
| `terrainVao` | 0: 1 × float · 1: 2 × `GL_UNSIGNED_SHORT`, not normalised (column, row), 4 · 2: 2 × `GL_SHORT`, normalised, 8 · 3: 4 × `GL_UNSIGNED_BYTE`, normalised, 12 | 16 B |
| `objectVao` | 0: 3 × float, 0 · 1: 3 × float, 12 · 2: 4 × float, 24 · 3: 1 × float, 40 | 44 B |
| `overlayVao` | 0: 2 × float, 0 · 1: 2 × float, 8 · 2: 4 × `GL_UNSIGNED_BYTE`, normalised, 16 | 20 B |
| `emptyVao` | none | — |

The element buffer of `terrainVao` is set once per grid size; that of `objectVao` changes with
every object draw.

## 12. One view, pass by pass

`Renderer::renderFrame(target, input)` draws the main view; `renderInset()` draws an inset.
Both call `renderView()` (`renderer.cpp:1108`). This is the full order of GPU work for one
view. `renderFrame()` also increments the frame counter (used for eviction) and resets the
statistics; `renderInset()` does neither, so an inset's draw calls add to the frame's.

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

Details of the order that the diagrams leave out:

- **Texture units are bound along the way** and stay bound: units 0–1 (transmittance,
  multiple scattering) and 2 (sky view) during the atmosphere step, 3 (Moon albedo) after it,
  5 (shadow array) after the shadow pass, 6 (orthophoto array) per chunk, 4 (resolved HDR)
  after the resolve.
- **The shadow pass uploads chunks too.** It walks all the streamer's chunks (not only the
  visible ones, a chunk outside the view can still cast into it) and calls `chunkFor()`, so a
  chunk can be uploaded there first.
- **The terrain pass runs in two loops.** The first culls the chunks against the frustum and
  uploads the visible ones; they are then sorted nearest first, and
  `OrthoTextures::prepare()` plans and uploads the imagery for the whole view at once; the
  second loop draws, nearest chunk first.
- **Insets repeat almost everything.** For its own camera an inset writes the uniform blocks
  again, recomputes the sky-view LUT and the sky irradiance, and renders its own shadow
  cascades into the same shadow map. It skips only the histogram, the exposure update and
  the chunk eviction. The transmittance and multiple-scattering LUTs are shared, since the
  visibility is the same.
- **Eviction** (`evictChunks()`) runs at the end of the main view only.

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

All three LUTs are `RGBA32F`, linear filtering, clamped (the sky view wraps in azimuth): 610 304
B together. They are written with `GL_WRITE_ONLY` image bindings and read through samplers
0–2.

`atmosphereFor(visibility)` (`renderer.cpp:284`) fills `AtmosphereUniforms` (lengths in km):

| Field | Value |
|---|---|
| `rayleigh` | `kRayleighExtinctionPerKm` (rgb), scale height 8 km |
| `mie` | scattering = 0.9 × aerosol extinction (grey), scale height 1.2 km |
| `mieExt` | aerosol extinction `aerosolExtinctionPerKm(visibility)` (Koschmieder 3.912 / V minus the Rayleigh share), phase asymmetry g = 0.8 |
| `ozone` | peak absorption (0.650, 1.881, 0.085) × 10⁻³ km⁻¹ at 25 km |
| `radii` | ground 6360 km, top of the atmosphere 6460 km, half-width of the ozone tent profile 15 km |
| `ground` | albedo 0.15 (grey) |

`sky_irradiance.comp` integrates the sky-view LUT over the upper hemisphere in 16 × 16 cells
uniform in cos θ and φ, weights each by cos θ, and adds π × the night-sky background
luminance (`u_misc.y`, tinted (0.8, 0.9, 1.1)). The result goes to `e_skyIrradiance` in lux.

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

The splits are `kDefaultShadowSplitsM` = {25, 120, 600} m (`shadow_cascades.hpp`), and the
first cascade starts at the camera's near plane (0.1 m). For each slice the CPU (in double)
computes a bounding sphere, rounds its radius up to 1/16 m (so the texel size does not change
when the camera turns), and snaps its centre to whole texels in world-fixed light coordinates
(so shadow edges do not crawl when the camera moves). The depth range is the sphere plus 50 m
behind it, away from the light (`depthExtraM`), for receivers. The result is an orthographic
light matrix from camera-relative position to light clip space (xy −1…1, depth 0 on the light
side … 1). A cascade's texel is `2 × radius / size`. For the default 60° field of view, a
16:9 window and 2048 texels, the radii are about 29, 141 and 706 m, so the texels are about
3 cm, 14 cm and 0.7 m.

GPU side:

| Item | Value |
|---|---|
| Texture | one `GL_TEXTURE_2D_ARRAY`, `DEPTH_COMPONENT32F`, 3 layers, 512–4096 texels (Settings, default 2048; `setSettings()` clamps to that range) |
| Framebuffers | one per layer, `glNamedFramebufferTextureLayer`, draw and read buffers `GL_NONE` |
| State | `ZERO_TO_ONE`, `GL_LESS`, clear 1, `GL_DEPTH_CLAMP` (casters in front of the slice still cast), `glPolygonOffset(1.5, 2)`, no culling, no blending |
| Casters | terrain chunks whose camera-relative box may fall inside the cascade (`boxInCascade()`: xy overlaps −1…1, not entirely beyond depth 1); opaque objects with `castsShadow` (translucent meshes never cast) |
| Cascade choice | by view-direction distance `dot(rel, s_forward)` against `s_far` |
| Sampling | `sampler2DArrayShadow` with `GL_COMPARE_REF_TO_TEXTURE`, `LEQUAL`: hardware 2×2 compare, plus 3×3 PCF in `shadow.glsl` (9 taps, one texel apart) |
| Bias | normal offset `texel × (1.5 + 2 (1 − n·l))` (larger at grazing light) + depth bias `0.5 × texel / depthRange` (half a texel in depth units) |
| Fade | `smoothstep(0.9 × 600 m, 600 m)`: shadows fade out over the last 10 % of cascade 2 |

When shadows are off (Settings) or no light casts, `ShadowUniforms.far.w` is 0 and
`shadowVisibility()` returns 1 without sampling. Unit 5 still holds a valid texture: the
1 × 1 map made by `loadResources()`, or the last map that was rendered.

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
- The culling box reaches below the chunk's lowest point by `2 × spacing + 5 % of the height
  range + 220 m`, to include the skirts and the outer walls of a bounded terrain.
- Chunks and meshes not drawn for more than 240 frames (`kChunkKeepFrames`, about 4 s at 60 Hz)
  are released by `evictChunks()`. The streamer's CPU cache can rebuild them.
- A change of grid size (mesh spacing) rebuilds the shared index buffer and drops every chunk.

### Orthophoto tiles

Aerial imagery is kept in **one** `GL_TEXTURE_2D_ARRAY` of `GL_SRGB8_ALPHA8` with mipmaps and
up to 8× anisotropic filtering (`src/core/graphics/ortho_textures.cpp`). Each chunk is
covered by 4 × 4 tiles (`kOrthoTilesPerChunk`). Every tile occupies one layer.

| Item | Value |
|---|---|
| Tile | 256 × 256 px by default (`kOrthoTilePx`; the source's `tilePx` option), full mip chain (9 levels) built on the CPU and uploaded level by level: no `glGenerateMipmap` |
| Bytes per layer | 349 524 B (≈ 341 KiB) for 256 px, mips included |
| Filtering | `LINEAR_MIPMAP_LINEAR`, `CLAMP_TO_EDGE`, anisotropy min(driver maximum, 8) when the driver offers `GL_MAX_TEXTURE_MAX_ANISOTROPY` (core since 4.6) |
| Capacity | starts at 32 layers, doubles up to min(`GL_MAX_ARRAY_TEXTURE_LAYERS`, budget / bytes per layer). The 1 GiB default allows 3072 layers of 256 px; drivers commonly allow 2048, which then is the limit (≈ 716 MB) |
| Growth | a new, larger array; the old layers are copied with `glCopyImageSubData`, every mip level |
| Uploads | at most 16 per frame (`kUploadsPerFrame`), counting re-uploads of tiles rebuilt with more data |
| Fallback | up to 3 ancestor levels (`kOrthoAncestorLevels`) |
| Budget fit | each view of a frame gets a share of the layers: the main view (the first) 3/4, leaving room for the insets and the next frames; each inset half of what the earlier views left. `prepare()` raises `levelBias` until the view's tiles and their ancestors fit in its share (tiles an earlier view of the frame already uses cost nothing); a view never uploads beyond its share |
| Upload order | in `prepare()`, coarsest level first, then finer levels, nearest chunk first within a level; `slotsFor()` never uploads |

```mermaid
flowchart TB
    BF["beginFrame(streamer, frame)<br/>new streamer -> forget all tiles,<br/>keep the array"] --> PR["prepare(visible chunks, nearest first)<br/>tiles + stand-ins over the view's share? -> levelBias++<br/>(use coarser tiles everywhere)"]
    PR --> MK["mark resident tiles of every level<br/>as used this frame"]
    MK --> LV["for each level, coarsest first,<br/>each tile nearest first"]
    LV --> RES{"tile built,<br/>resident and up to date?"}
    RES -- "not resident, uploads < 16" --> FREE{"free layer?"}
    RES -- "resident, rebuilt since" --> UPL
    FREE -- yes --> UPL["glTextureSubImage3D, every mip"]
    FREE -- "no: grow x2 up to budget / GL_MAX_ARRAY_TEXTURE_LAYERS" --> GROW["new array,<br/>glCopyImageSubData old layers"]
    FREE -- "no: full" --> LRU["evict least recently used tile<br/>not needed this frame"]
    GROW --> UPL
    LRU --> UPL
    UPL --> LV
    RES -- "yes, or 16 uploads reached" --> SF["slotsFor(chunk) for each drawn chunk:<br/>finest resident tile or ancestor<br/>slot = (layer, scale, offset)"]
    SF --> SH["u_orthoSlots[16] (location 6)<br/>texture unit 6"]
```

A change of the memory budget (Settings) drops the array itself (`setBudget()` → `clear()`);
so does a tile of another pixel size.

**Slots.** `slotsFor()` fills 16 `vec4`s, one per tile of the chunk, row by row (z, then x):
`(layer, scale, offsetX, offsetZ)`. A resident tile of the wanted level gives
`(layer, 1, 0, 0)`; an ancestor *m* levels up gives `scale = 2⁻ᵐ` and the offset of the child
inside it; layer −1 means no imagery for that tile. `u_orthoOn` is 0 when the chunk has no
slot at all, and the terrain then uses its procedural materials only.

`terrain.frag` reads the slot of the fragment's cell and samples with `textureGrad`, using
derivatives of the continuous chunk position, so mip selection has no seams at tile borders.
Imagery is premultiplied by its coverage and blended over the procedural materials, so the
edge of a dataset fades softly. The frame never waits for imagery: missing tiles show a
blurrier ancestor and sharpen over the next frames. Because the coarsest levels are uploaded
first, a few uploads give every visible chunk a stand-in, even right after the camera turns
towards terrain whose tiles were evicted.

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
pre-exposure from SSBO 0), clamped to 60 000 to stay inside `RGBA16F` (largest finite value
65 504). `sky.frag`, `stars.frag` and `precipitation.vert` apply the same multiplication and
clamp themselves.

Precipitation types reach the GPU as a code in `WeatherUniforms.precip.x`: 0 none,
1 drizzle, 2 rain, 3 snow, 4 sleet. The particle count comes from the weather (`particles`);
0 skips the draw.

## 17. HDR targets, resolve, exposure and tone mapping

### Targets

`HdrTargets` (`renderer.cpp:385`) holds the offscreen targets of one view. There are two sets:
one for the main view and one shared by the insets (drawn one after the other). The two insets
have the same logical size, so the set is normally reused; at a fractional device pixel ratio
their rounded widths can differ by one pixel, and the set is then rebuilt between them. Targets
are rebuilt only when the size or the sample count changes. Framebuffer completeness is
checked after every rebuild.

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

The Settings tab offers 0, 2, 4 or 8 samples (default 4). `Renderer::setSettings()` clamps the
value to 0–8 and turns 1 into 0; `renderView()` then caps it at `GL_MAX_SAMPLES`. The resolve
is a `NEAREST` blit of the colour only: depth is never resolved, since nothing reads it after
the scene.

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

The numbers behind the diagram (`histogram.comp`, `exposure.comp`, `tonemap.frag`; the CPU
copy of the formulas is `exposure.cpp`):

| Step | Detail |
|---|---|
| Histogram | absolute luminance `L = luminance(rgb) / e_exposure`; bin 0 = black (L ≤ 2⁻¹⁶); bins 1–255 cover log₂ L from −16 to 18 (≈ 1.5 × 10⁻⁵ to 2.6 × 10⁵ cd/m²) linearly |
| Average | mean of log₂ L over the pixels between the 10 % and 98 % points of the histogram |
| Target EV100 | `EV = log₂(L_avg × 100 / 12.5)`, plus a dark-scene bias `clamp((8 − EV) × 0.35, 0, 6)` (night stays darker than day), plus the compensation; clamped to −12 … 18 |
| Adaptation | `EV += (target − EV)(1 − e^(−dt/τ))`, τ = 0.6 s when the target is lower (scene got darker), 2.5 s when higher. Manual mode uses `u_manualEv`; a reset jumps to `estimateEv100()`, a CPU estimate from the Sun, the Moon and twilight |
| Pre-exposure | `e_exposure = 1 / (1.2 × 2^EV100)` (saturation-based), initial EV100 = 12 |
| White balance | constant matrix that makes a 6000 K blackbody neutral (`kDaylightWhiteK`, `whiteBalanceMatrix()`) |
| Mesopic blend | photopic weight `clamp((log₁₀ L + 2.5) / 3, 0, 1)`: full colour above ≈ 3 cd/m², fully scotopic (desaturated, blue-shifted by (0.85, 0.95, 1.15)) below ≈ 0.003 cd/m² |
| Curve | ACES fit by Narkowicz (2015), then the sRGB transfer function |
| Lens drops | only when `u_lens.x` (wetness) > 0: drops on a grid of cells one eighth of the view's height |

## 18. Insets and the 2D overlay (HUD)

In chase mode two small views (top and behind) are drawn into the same back buffer after the
main view; then the 2D overlay goes over everything:

```
 ┌───────────────────────────────────────────────────────────────┐
 │ Window back buffer (default framebuffer)                      │
 │                                                               │
 │   main view: renderFrame(target, frame)                       │
 │                                                               │
 │   renderOverlay(target, overlay): HUD panels, compass,        │
 │   mission, markers, inset frames, map data attribution        │
 │                                                               │
 │ ┌──────────────┐                             ┌──────────────┐ │
 │ │ top view     │  renderInset(target, rect,  │ behind view  │ │
 │ │ inset (N up) │  frame with another camera) │ inset        │ │
 │ └──────────────┘                             └──────────────┘ │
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

Geometry (`Viewport::chaseInsetRects()`): both insets sit along the bottom edge, the top view
in the left corner and the behind view in the right one, 12 px × HUD scale from the edges. An
inset is 16:9 and 22 % of the view's width, unless that would make it taller than 28 % of the
view's height. The HUD scale is `clamp(height / 720, 0.8, 2)`. Insets appear only in chase
mode, and only when the view is at least 320 × 240 logical pixels. `renderInset()` clips the
rectangle to the target and skips an inset smaller than 2 × 2 pixels.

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
on first use as a **signed distance field** (`FT_RENDER_MODE_SDF`, FreeType 2.11 or newer;
`kBasePx` = 48 px per em, spread `kSpreadPx` = ±10 px) and shelf-packed, with 1 empty texel
between glyphs, into one R8 atlas (512² texels, doubled when full, at most 4096²). The
renderer uploads the whole atlas again (`glTextureSubImage2D`, unpack alignment 1) whenever
its `version()` changes, which only happens when a new character appears; a new texture is
made only when the atlas grows. One atlas serves every text size: the field is scaled.

**Drawing it (GPU).** `Renderer::renderOverlay()` draws in two steps:

```mermaid
flowchart TB
    V["Overlay vertices, one upload<br/>glyph atlas, uploaded if changed"] --> D
    D["Overlay target: RGBA8, 4x MSAA, depth-stencil<br/>for each command:<br/>shape: stencil NOTEQUAL ref, then REPLACE<br/>text: halo or glyphs from the distance field"]
    D -- "blit (resolve)" --> RES["Resolved RGBA8<br/>premultiplied alpha"]
    RES -- "overlay_composite.frag<br/>blend ONE, ONE_MINUS_SRC_ALPHA" --> BB[("Back buffer")]
```

1. **Into the overlay target.** Colour cleared to transparent black, stencil to 0; blending
   `ONE, ONE_MINUS_SRC_ALPHA` (premultiplied; `overlay.frag` multiplies the straight-alpha
   vertex colour by its alpha). Each **shape** command gets its own stencil reference
   (1, 2, 3 …) with `glStencilFunc(NOTEQUAL, ref)` and `glStencilOp(KEEP, KEEP, REPLACE)`: a
   sample is drawn only if it does not hold that value yet, then takes it. Triangles of one
   shape that overlap (the joints of a stroke, a ring's inner edge) are therefore blended
   **once**: a translucent line has no darker joints, as with `QPainter`. After 255 shapes the
   stencil is cleared and the references start again at 1. Anti-aliasing of shapes comes from
   the 4 samples. **Text** commands write no stencil (`ALWAYS`, mask 0) and sample the glyph
   field: distance in device pixels `d = (field − 0.5) · scale + offset`, coverage
   `clamp(d + 0.5, 0, 1)`, fragments with coverage 0 discarded. The halo command uses
   `offset = (outline + thicken) / 2`, the glyph command `offset = thicken / 2`, which
   reproduces `QPainter` stroking the glyph outline with a pen of that width. `scale` and
   `offset` are given in overlay units and multiplied by the device pixel ratio
   (`u_distance`, location 3). Commands may carry a clip rectangle, applied as a scissor rounded
   outwards to whole device pixels and flipped to OpenGL's bottom-up rows: the map marker is
   clipped to the top inset.
2. **Over the frame.** The multisampled target is resolved by a `NEAREST` blit, then a
   full-screen triangle (`overlay_composite.frag`, `texelFetch` at `gl_FragCoord`, texture
   unit 8) blends it over the target with premultiplied alpha.

The overlay target uses `min(4, GL_MAX_SAMPLES)` samples, or none if that is below 2; its
depth-stencil attachment is `GL_DEPTH24_STENCIL8` (only the stencil is used). It follows the
target's size and is rebuilt only when that changes. `renderOverlay()` returns at once when the
overlay holds no command.

Colours are 8-bit sRGB values blended as stored (no `FRAMEBUFFER_SRGB`), as `QPainter` did, so
the HUD looks the same. The inset frame's light line is snapped to whole device pixels.

After the overlay the renderer leaves a neutral state: program 0, VAO 0, blending, stencil and
scissor tests off, stencil mask 0xFF. Then the viewport swaps the buffers, releases the
context (`doneCurrent()`) and schedules the next frame.

## 19. GPU state per pass

| Pass | Framebuffer | Viewport | Depth test / func / write | Cull | Blend | Other |
|---|---|---|---|---|---|---|
| LUTs, sky irradiance | — | — | — | — | — | compute |
| Shadow cascade *i* | shadow FBO *i* | shadow size² | on / `LESS` / yes, clear 1 | off | off | `DEPTH_CLAMP`, polygon offset 1.5, 2; `ZERO_TO_ONE` |
| Terrain, opaque objects | HDR scene | view size | on / `GREATER` / yes, clear 0 | back, CCW | off | `ZERO_TO_ONE`; `MULTISAMPLE` when samples > 0; colour cleared to (0, 0, 0, 1) |
| Water | HDR scene | view size | on / `GREATER` / yes | **off** | off | empty VAO |
| Sky | HDR scene | view size | on / `GEQUAL` / **no** | off | off | full-screen triangle |
| Stars | HDR scene | view size | on / `GEQUAL` / no | off | `ONE, ONE` | `PROGRAM_POINT_SIZE` |
| Translucent objects | HDR scene | view size | on / `GREATER` / no | off | `SRC_ALPHA, ONE_MINUS_SRC_ALPHA` | |
| Precipitation | HDR scene | view size | on / `GREATER` / no | off | `SRC_ALPHA, ONE_MINUS_SRC_ALPHA` | empty VAO |
| Resolve | scene → resolve | — | — | — | — | blit |
| Histogram | — | — | — | — | — | compute |
| Tone map | back buffer | view rectangle | **off** | off | off | `FRAMEBUFFER_SRGB` off; `NEGATIVE_ONE_TO_ONE` |
| Exposure | — | — | — | — | — | compute |
| Overlay shapes and text | overlay FBO (4× MSAA) | window size | off | off | `ONE, ONE_MINUS_SRC_ALPHA` | stencil once per shape; scissor per command; colour mask all on |
| Overlay resolve | overlay → resolved | — | — | — | — | blit |
| Overlay composite | back buffer | window size | off | off | `ONE, ONE_MINUS_SRC_ALPHA` | full-screen triangle; stencil off; `FRAMEBUFFER_SRGB` off |

The state is changed incrementally: each step switches only what differs from the step
before it, so the passes depend on their order. The sky and stars inherit the depth test from
the opaque pass, the tone map relies on the scene pass having switched depth test, blending
and culling off at its end, and the overlay composite keeps the overlay pass's blend function.
Reordering passes therefore means checking this table. The uniform blocks, storage buffers
and texture units stay bound for the whole view (section 10). Only `renderOverlay()` restores
a neutral state at its end (section 18). `GL_MULTISAMPLE`, enabled by default in OpenGL, is
never disabled.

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
made every 0.5 s (`Viewport::exposureClock_`, at least 500 ms) to show the EV100 in the
interface. `readExposure()` (`renderer.cpp:876`):

1. `glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT)`, so the copy sees the compute shaders'
   writes;
2. `glCopyNamedBufferSubData` of the 48-byte header of SSBO 0 into `exposureReadback`, a
   buffer in host memory (`GL_CLIENT_STORAGE_BIT`, persistently and coherently mapped once in
   `loadResources()`);
3. `glFenceSync`, then `glClientWaitSync` with `GL_SYNC_FLUSH_COMMANDS_BIT` and a 1 s
   timeout; on timeout or failure the read-out is empty (EV100 0) for this time;
4. `memcpy` from the mapping.

Reading the SSBO directly with `glGetNamedBufferSubData` would make the NVIDIA driver move it
out of video memory (a "Buffer performance warning" in the debug log). That direct read
remains only as a fallback, used if the mapping failed.

`readPixels()` reads `GL_BACK` of the default framebuffer (or `COLOR_ATTACHMENT0` of an FBO)
as RGBA8 with pack alignment 1, flips the rows so they start at the top, and sets alpha to 255.

Buffer swaps are paced by V-Sync: after `swapBuffers()` the viewport queues the next
simulation step and `requestUpdate()`; the next frame is drawn on the `UpdateRequest` event
(FRAME_PIPELINE §4).

## 21. Caches, eviction and GPU memory

| Resource | Size | At 1920 × 1080, defaults | Lifetime |
|---|---|---|---|
| HDR targets (main) | w × h × ((8 B colour + 4 B depth) × samples + 8 B resolved); without MSAA w × h × 12 B | 116 MB (4×) | until the size or MSAA changes |
| HDR targets (insets) | the same, at inset size | 5.6 MB for a 422 × 238 inset | idem |
| Shadow map | 3 × size² × 4 B | 50 MB (48 MiB) at 2048² | until the size changes |
| Atmosphere LUTs | 610 304 B | 0.6 MB | whole session |
| Moon albedo | `R16F`, full mip chain | small | whole session |
| Terrain chunk buffers | 16 B × (n² + 4n) per chunk | 275 kB per chunk (n = 129) | 240 frames after last use |
| Shared chunk index buffer | 2 B × (6 (n − 1)² + 24 (n − 1)) | 203 kB | until the grid size changes |
| Mesh buffers | 44 B × vertices + 4 B × indices | — | 240 frames after last use |
| Orthophoto array | 349 524 B × layers (256-px tiles) | up to 1 GiB, or ≈ 716 MB at a 2048-layer driver limit | grows by doubling; least recently used tiles reused |
| Stars SSBO | 32 B × stars | — | replaced when the star list changes (once a simulated day) |
| Exposure SSBO + read-back | 1072 B + 48 B | — | whole session |
| Overlay target | w × h × ((4 B colour + 4 B depth-stencil) × samples + 4 B resolved) | 75 MB (4×) | until the window size changes |
| Overlay vertex buffer | 20 B × vertices, at least 64 KiB, doubled when needed | — | whole session |
| Glyph atlas | `R8`, 512² B (256 KiB), doubled when full, at most 4096² (16 MiB) | 256 KiB | whole session; re-uploaded when a new glyph is added |

A memory budget smaller than the visible tiles makes the frame use coarser tiles for every
chunk (`levelBias`), rather than leaving holes.

## 22. Debugging, statistics and tests

- **Debug output.** Start with `--gl-debug` (or use a Debug build). The context is created
  with the debug flag, and `Renderer::initialize()` installs a `GL_KHR_debug` callback with
  synchronous output. Driver messages go to the application log at a level that follows their
  severity: high → error, medium → warn, low → debug, notification → trace.
- **Shader errors.** Reported with the source file and line, include files included
  (section 7). At start-up they appear in a dialog; during hot reload, in the log.
- **Framebuffer checks.** HDR, overlay and shadow framebuffers are checked with
  `glCheckNamedFramebufferStatus` whenever they are (re)built; an incomplete one is logged as
  an error and the frame goes on.
- **Object names.** `loadResources()` logs the names of the shadow, light and weather UBOs
  and of the three LUT textures at `info` level, to find them in a RenderDoc or apitrace
  capture.
- **Frame statistics.** `Renderer::lastStats()` returns a `FrameStats`: draw and dispatch
  calls (compute dispatches count as draw calls), chunks drawn and culled, objects, shadow
  cascades, spot lights, precipitation particles, triangles, resident chunks, orthophoto
  tiles, bytes and uploads, overlay commands. The counters are reset by `renderFrame()`, so
  they cover the main view, the insets and the overlay of one frame. The status bar shows the
  frame rate (measured over at least 250 ms) and chunk counts from them (`MainWindow`,
  `statsUpdated`).
- **Tests.**
  - `tests/unit/renderer_test.cpp`: the renderer without a context: requires 4.5, starts
    uninitialised, a null loader or one that resolves no function is an error,
    `renderFrame()` without a context does nothing, the clear colour can be changed.
  - `tests/unit/overlay_test.cpp`: without a context: UTF-8, triangulation, shape commands,
    clip rectangles, glyph atlas (metrics, packing, fallback fonts), text alignment and
    eliding, HUD fonts and layout, projection to the screen.
  - `tests/integration/opengl_test.cpp`: on a real 4.5 core context (skipped if none), the
    early check agrees with the renderer, the renderer initialises and clears a target, and
    the main window's viewport becomes ready, draws the drone, the HUD, the inset frames,
    mission items and obstacle figures (read back with `Viewport::grabFramebuffer()`),
    receives keys while the main window's shortcuts still work, sends no simulation signal
    while the 3D view paints, and survives `recreateContext()`.
  - `tests/integration/hud_overlay_test.cpp`: the HUD drawn by `renderOverlay()` into an
    offscreen framebuffer (weather line, position panel plate, ground gauges), and a
    translucent self-crossing stroke blended only once.
  - `tests/integration/scene_render_test.cpp`: every shader compiles, and shader errors name
    the file and line. Scenes have the expected image properties: noon, sunset, full Moon
    (the disc lit towards the Sun), moonless night with stars, the drone's shadow at noon, an
    inset drawn into its rectangle with the main exposure, a headlight at night, overcast
    (grey sky, darker ground, no drone shadow, no stars at night), broken clouds, fog, rain
    and snow, wet and snow-covered ground, orthophotos within the GPU budget, raindrops on the
    lens, lightning, manual exposure. `FrameTimeAt1080p` prints the frame time with and
    without heavy weather, and on hardware drivers (not llvmpipe or softpipe) expects less
    than 16.7 ms; it is skipped on GitHub Actions. Property checks are used instead of golden images, which differ between
    drivers.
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
| Renderer implementation, UBO mirrors, program list (`ProgramId`), passes | `src/core/graphics/renderer.cpp` |
| Spot-light limit (`kMaxSpotLights`) | `src/core/graphics/include/ds/graphics/light.hpp` |
| `StarInstance` (Stars SSBO element) | `src/core/graphics/include/ds/graphics/sky_model.hpp` |
| Cascade splits (`kDefaultShadowSplitsM`) | `src/core/graphics/include/ds/graphics/shadow_cascades.hpp` |
| Daylight white point, EV100 ↔ exposure | `src/core/graphics/include/ds/graphics/exposure.hpp` |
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

## Annex A. Acronyms and abbreviations

| Term | Meaning | Where |
|---|---|---|
| ACES | Academy Color Encoding System; here its filmic tone curve, in the fit by Narkowicz (2015) | §17 |
| AMD | Advanced Micro Devices, GPU vendor | §7 |
| AMSL | Above Mean Sea Level | §10 |
| CCW | Counter-clockwise (winding of front faces) | §19 |
| CPU | Central Processing Unit | throughout |
| DSA | Direct State Access: OpenGL 4.5 functions (`glCreate*`, `glNamed*`, `glTexture*`) that change an object without binding it | §1, §6 |
| EGL | Khronos interface between OpenGL and the native window system (Wayland, embedded) | §4 |
| EGSR | Eurographics Symposium on Rendering | §13 |
| EV, EV100 | Exposure Value; EV100 is the exposure value at ISO 100 | §17 |
| FBO | Framebuffer Object | §6, §17, §18 |
| GL | OpenGL (Open Graphics Library) | throughout |
| glad | OpenGL function loader generator (a name, not an acronym) | §4 |
| GLSL | OpenGL Shading Language | §7 |
| glTF | GL Transmission Format (Khronos 3D model format) | §23 |
| GLX | OpenGL Extension to the X Window System | §4 |
| GPU | Graphics Processing Unit | throughout |
| GUI | Graphical User Interface; the GUI thread is Qt's main thread | §2, §5 |
| HDR | High Dynamic Range | §1, §17 |
| HUD | Head-Up Display: the instruments drawn over the 3D view | §18 |
| KHR | Khronos: prefix of extensions ratified by the Khronos Group (`GL_KHR_debug`) | §4, §22 |
| LRU | Least Recently Used (eviction order) | §15, §21 |
| LUT | Look-Up Table, here a texture of precomputed values | §13 |
| MSAA | Multisample Anti-Aliasing | §17, §18 |
| NDC | Normalised Device Coordinates (−1 … 1), as in `v_ndc` | §7 |
| OBJ | Wavefront OBJ 3D model format | §23 |
| PCF | Percentage-Closer Filtering (soft shadow edges) | §14 |
| PDF | Portable Document Format | header |
| PGM | Portable GrayMap image (`moon_albedo.pgm`) | §3 |
| RAII | Resource Acquisition Is Initialisation: an object owns a resource and frees it in its destructor | §6 |
| Rec. 709 | ITU-R Recommendation BT.709: HD television primaries, whose luminance weights `luminance()` uses | §7 |
| SDF | Signed Distance Field | §18 |
| sRGB | Standard RGB colour space (IEC 61966-2-1) and its transfer curve | §17, §18 |
| SSBO | Shader Storage Buffer Object | §10 |
| std140, std430 | Standard memory layouts of GLSL uniform and storage blocks | §10 |
| UBO | Uniform Buffer Object | §10 |
| UTF-8 | Unicode Transformation Format, 8-bit | §22 |
| VAO | Vertex Array Object | §11 |
| V-Sync | Vertical synchronisation: buffer swaps wait for the display refresh | §5, §20 |

**Format names.** OpenGL internal formats list their channels, then the bits per channel,
then the type: no suffix means unsigned normalised (0 … 1), `F` means floating point. So
`R8` is one 8-bit channel, `R16F` one 16-bit float, `RGBA8` four 8-bit channels, `RGBA16F`
and `RGBA32F` four 16- or 32-bit floats, `SRGB8_ALPHA8` sRGB-encoded colour with linear
alpha, `DEPTH_COMPONENT32F` 32-bit float depth, and `DEPTH24_STENCIL8` 24-bit depth with an
8-bit stencil. In vertex layouts `snorm16` is a signed 16-bit integer read as −1 … 1 and
`unorm8` an unsigned 8-bit integer read as 0 … 1.
