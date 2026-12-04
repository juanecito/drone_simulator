# OpenGL en Drone Simulator

| Campo                 | Valor |
|-----------------------|-------|
| Documento             | OpenGL en Drone Simulator — referencia técnica |
| Versión del documento | 1.1 |
| Versión del software  | Drone Simulator 0.5.0, rama `main` en el commit `486b603` |
| Fecha                 | 2026-12-02 |
| Autor                 | Juan Maria Gomez Lopez |
| Licencia              | MIT — Copyright (c) 2026 Juan Maria Gomez Lopez (véase [`LICENSE`](../LICENSE)) |
| Idioma                | Español. Traducción de [OPENGL.md](OPENGL.md) ([PDF](OPENGL.pdf)), versión 1.1; en caso de discrepancia prevalece el original en inglés |

**Historial.** 1.0 (2026-12-01): el contexto OpenGL único y el HUD dibujado por el
renderizador. 1.1 (2026-12-02): revisado contra el código, valores más precisos en todo el
documento, anexo de acrónimos, traducción al español.

Cómo usa OpenGL la aplicación: cómo se crea y comprueba el contexto, cómo lo comparten Qt y
el renderizador (que no depende de Qt), qué objetos de GPU existen y quién es su propietario,
cómo se construyen los shaders y qué hace en la GPU cada pasada de un fotograma, punto de
enlace a punto de enlace.

La descripción corresponde a la rama `main` posterior a la versión 0.5.0 (commit `486b603`,
diciembre de 2026): un único contexto OpenGL, propiedad de la ventana de la vista 3D, con el
HUD dibujado por el renderizador. Las rutas de ficheros son relativas a la raíz del
repositorio. Los números de línea (`fichero:línea`) son los de ese commit; cambian a medida
que cambia el código, así que la referencia fiable es la función que se nombra junto a ellos.
[FRAME_PIPELINE.md](FRAME_PIPELINE.md) explica el fotograma completo (hilos, simulación,
instantáneas, cámaras). Este documento baja un nivel más, solo en la parte de OpenGL.

Unidades usadas en todo el documento: B (bytes), kB = 1000 B, KiB = 1024 B, MB = 10⁶ B,
MiB = 2²⁰ B; los tamaños en píxeles son píxeles del dispositivo salvo que se diga otra cosa.
Los números usan el punto decimal, como en el código.

Los nombres de clases, funciones, variables, ficheros y constantes se dejan en inglés, tal
como aparecen en el código. El [Anexo A](#anexo-a-acrónimos-y-abreviaturas) explica los
acrónimos.

Los diagramas están escritos en [Mermaid](https://mermaid.js.org/). GitHub, GitLab y la
mayoría de los editores de Markdown los dibujan. Para generar un PDF con los diagramas
dibujados: `scripts/docs/md_to_pdf.sh docs/OPENGL_es.md`.

## Índice

1. [Visión general](#1-visión-general)
2. [Capas: Qt, el viewport y el renderizador](#2-capas-qt-el-viewport-y-el-renderizador)
3. [Creación del contexto y comprobaciones](#3-creación-del-contexto-y-comprobaciones)
4. [Carga de funciones sin Qt: glad](#4-carga-de-funciones-sin-qt-glad)
5. [Contextos y su ciclo de vida](#5-contextos-y-su-ciclo-de-vida)
6. [Objetos de GPU y propiedad](#6-objetos-de-gpu-y-propiedad)
7. [Shaders](#7-shaders)
8. [Coordenadas y precisión](#8-coordenadas-y-precisión)
9. [Profundidad Z invertida](#9-profundidad-z-invertida)
10. [Puntos de enlace: bloques uniform, búferes de almacenamiento, texturas](#10-puntos-de-enlace-bloques-uniform-búferes-de-almacenamiento-texturas)
11. [Formatos de vértice](#11-formatos-de-vértice)
12. [Una vista, pasada a pasada](#12-una-vista-pasada-a-pasada)
13. [Tablas de consulta de la atmósfera](#13-tablas-de-consulta-de-la-atmósfera)
14. [Mapas de sombras en cascada](#14-mapas-de-sombras-en-cascada)
15. [Bloques de terreno y texturas de ortofoto](#15-bloques-de-terreno-y-texturas-de-ortofoto)
16. [Objetos, agua, cielo, estrellas y precipitación](#16-objetos-agua-cielo-estrellas-y-precipitación)
17. [Destinos HDR, resolución, exposición y mapeo de tonos](#17-destinos-hdr-resolución-exposición-y-mapeo-de-tonos)
18. [Vistas insertadas y la superposición 2D (HUD)](#18-vistas-insertadas-y-la-superposición-2d-hud)
19. [Estado de la GPU en cada pasada](#19-estado-de-la-gpu-en-cada-pasada)
20. [Sincronización y barreras de memoria](#20-sincronización-y-barreras-de-memoria)
21. [Cachés, liberación y memoria de GPU](#21-cachés-liberación-y-memoria-de-gpu)
22. [Depuración, estadísticas y pruebas](#22-depuración-estadísticas-y-pruebas)
23. [Mapa del código fuente](#23-mapa-del-código-fuente)

[Anexo A. Acrónimos y abreviaturas](#anexo-a-acrónimos-y-abreviaturas)

## 1. Visión general

La aplicación necesita un contexto **OpenGL 4.5 core profile**. Todos los objetos de GPU se
crean con Direct State Access (DSA: `glCreate*`, `glNamed*`, `glTexture*`), de modo que se
modifican sin tener que enlazarlos antes. La escena se dibuja en unidades físicas (luminancia
en cd/m², iluminancia en lux) en un destino fuera de pantalla **HDR, multimuestreado y con Z
invertida**. Un compute shader lo mide y una pasada a pantalla completa aplica el mapeo de
tonos y lo escribe en el búfer trasero de la ventana. Después el renderizador dibuja encima
el HUD como superposición 2D, en el mismo contexto, y el viewport intercambia los búferes. En
el camino del fotograma no hay `QPainter` ni contexto de composición de Qt.

```mermaid
flowchart LR
    subgraph QT["Qt (src/app)"]
        MAIN["main.cpp<br/>QSurfaceFormat 4.5 core"]
        VP["Viewport<br/>QWindow + QOpenGLContext"]
    end
    subgraph SIM["ds::sim (sin Qt)"]
        HUD["hud_overlay<br/>HUD, marcos de las vistas insertadas,<br/>brújula, atribución"]
    end
    subgraph GFX["ds::graphics (sin Qt)"]
        R["Renderer"]
        SL["ShaderLibrary"]
        GL["gl:: manejadores RAII"]
        OT["OrthoTextures"]
        OV["Overlay + GlyphAtlas<br/>(FreeType SDF)"]
    end
    subgraph GPU["GPU"]
        CS["Cómputo:<br/>LUT, histograma, exposición"]
        RS["Rasterizado:<br/>sombras, terreno, objetos,<br/>agua, cielo, estrellas, lluvia"]
        OP["Rasterizado:<br/>superposición 2D"]
        FB[("Búfer trasero de la ventana<br/>(framebuffer por defecto)")]
    end
    SHD[/"assets/shaders/*.vert .frag .comp .glsl"/]

    MAIN --> VP
    VP -- "initialize(loader)<br/>loadResources()<br/>renderFrame(FrameInput)<br/>renderOverlay(Overlay)" --> R
    VP -- "drawHud()" --> HUD --> OV
    R --> SL
    SL -- "lee y expande #include" --> SHD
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

## 2. Capas: Qt, el viewport y el renderizador

El módulo gráfico (`src/core/graphics`) no depende de Qt (SPECIFICATION §3.1). Sus cabeceras
públicas tampoco exponen tipos de GL ni de glad: `glad`, `OpenGL::GL` y FreeType se enlazan
como `PRIVATE` (`src/core/graphics/CMakeLists.txt`). La parte de Qt solo le pasa cuatro
cosas:

| Desde Qt | Tipo en `renderer.hpp` | Qué es |
|---|---|---|
| Un resolvedor de funciones | `GlProcLoader` + `void* user` | envuelve `QOpenGLContext::getProcAddress` |
| El framebuffer de destino | `FrameTarget` | `QOpenGLContext::defaultFramebufferObject()` (0: el búfer trasero de la ventana), tamaño en píxeles del dispositivo |
| La descripción del fotograma | `FrameInput` | cámara, cielo, bloques de terreno, objetos, luces, meteorología, exposición |
| La superposición 2D | `Overlay` (`overlay.hpp`) | triángulos del HUD, construidos por `ds::sim::drawHud()` sin Qt |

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

Todos los métodos de `Renderer`, incluido su destructor, deben ejecutarse en el hilo
propietario del contexto activo: el hilo GUI de Qt. Lo mismo vale para `GlyphAtlas`, que
rasteriza los glifos la primera vez que se usan.

## 3. Creación del contexto y comprobaciones

```mermaid
sequenceDiagram
    autonumber
    participant M as main()
    participant QF as QSurfaceFormat
    participant CK as checkOpenGlContext
    participant W as Viewport (QWindow)
    participant R as Renderer

    M->>QF: setDefaultSurfaceFormat(debug)<br/>4.5 core, profundidad 24, stencil 8, muestras 0,<br/>ResetNotification
    Note over M,QF: antes de que exista QApplication
    M->>CK: sondeo con una QOffscreenSurface
    CK->>CK: glGetIntegerv MAJOR, MINOR, PROFILE_MASK
    alt inferior a 4.5 o no core
        CK-->>M: error, diálogo fatal, salida
    end
    M->>W: MainWindow construye el viewport,<br/>carga la fuente del HUD (FreeType),<br/>lo incrusta con createWindowContainer
    Note over W: primer exposeEvent
    W->>W: initializeGl: nuevo QOpenGLContext,<br/>create, makeCurrent(this)
    W->>R: initialize(resolveGlFunction, context)
    R->>R: gladLoadGLUserPtr, comprueba de nuevo la versión,<br/>activa KHR_debug si es un contexto de depuración
    W->>R: loadResources(directorio de shaders, textura lunar)
    W->>W: renderNow: fotograma, swapBuffers, scheduleFrame
```

**Formato de superficie** (`src/app/main.cpp:41`). OpenGL 4.5, core profile, profundidad de
24 bits, stencil de 8 bits y **sin multimuestreo**: la ventana solo recibe la imagen con el
mapeo de tonos aplicado y la superposición, mientras que el multimuestreo se hace en los
destinos HDR y de superposición propios del renderizador (secciones 17 y 18). La opción
`ResetNotification` hace que la pérdida del dispositivo gráfico aparezca como un contexto no
válido (sección 5). Con `--gl-debug`, o en compilaciones Debug, el contexto recibe además la
opción `DebugContext`.

**Sondeo inicial** (`src/app/opengl_check.cpp`). Antes de que exista ninguna ventana, se
consulta con `glGetIntegerv` un contexto desechable sobre una `QOffscreenSurface`. No se
confía en el formato que informa Qt: algunas plataformas devuelven el formato pedido aunque
hayan creado un contexto antiguo (legacy). Si la versión o el perfil no son correctos, el
usuario ve un diálogo con la versión, el renderizador y el fabricante detectados, y la
aplicación termina.

**Segunda comprobación** (`Renderer::initialize`, `src/core/graphics/renderer.cpp:64`). Las
mismas comprobaciones se repiten sobre el contexto real, porque el contexto del viewport
puede ser distinto del sondeo. La versión se lee con
`glGetIntegerv(GL_MAJOR_VERSION / GL_MINOR_VERSION)`, el perfil con `GL_CONTEXT_PROFILE_MASK`
y el indicador de depuración con `GL_CONTEXT_FLAGS`. El resultado es un `GlInfo` (major,
minor, cadena de versión, fabricante, renderizador, core, debug), que se muestra en la barra
de estado mediante `Viewport::glReady` como `OpenGL <major>.<minor> — <renderizador>`. La
versión requerida está en un único sitio, `Renderer::kRequiredMajor` / `kRequiredMinor`
(`renderer.hpp`), que también usan `main.cpp` y el sondeo.

`loadResources()` (shaders, búferes, texturas de las LUT, el mapa de albedo lunar
`assets/sky/moon_albedo.pgm`) solo se ejecuta cuando el viewport tiene una escena; un
viewport sin escena solo borra su ventana (`Renderer::renderFrame(target)`).

## 4. Carga de funciones sin Qt: glad

El renderizador llama a OpenGL a través de [glad 2](https://github.com/Dav1dde/glad),
generado para `gl:core=4.5` con la extensión `GL_KHR_debug` (`third_party/glad`). glad no
sabe nada de Qt. El viewport le da una función C que reenvía a Qt:

```cpp
// src/app/viewport.cpp:37
graphics::GlProcAddress resolveGlFunction(void* user, const char* name) {
    return static_cast<QOpenGLContext*>(user)->getProcAddress(name);
}
// ...
renderer_->initialize(&resolveGlFunction, context_.get());
```

`GlProcLoader` tiene exactamente la firma de `GLADuserptrloadfunc` de glad, así que
`gladLoadGLUserPtr(loader, user)` rellena todos los punteros `gl*` para el contexto activo.

```mermaid
flowchart LR
    R["Renderer::initialize"] -- "gladLoadGLUserPtr(loader, ctx)" --> G["glad<br/>gl.c"]
    G -- "para cada nombre:<br/>loader(ctx, 'glCreateBuffers')" --> L["resolveGlFunction"]
    L -- "getProcAddress" --> Q["QOpenGLContext"]
    Q -- "dirección" --> D["Controlador<br/>libGL / libGLX / EGL"]
    G -. "rellena los punteros a función" .-> R
```

Las `QOpenGLFunctions` propias de Qt se usan en un único lugar: el sondeo inicial, que se
ejecuta antes de que exista el renderizador.

## 5. Contextos y su ciclo de vida

### Cuántos contextos

Mientras se ejecuta, la aplicación tiene **un** contexto OpenGL, más un segundo que solo
existe un instante durante el arranque.

| # | Contexto | Lo crea | Vida | Propósito |
|---|---|---|---|---|
| 1 | Sondeo de arranque | `checkOpenGlContext()` (`src/app/opengl_check.cpp:41`): un `QOpenGLContext` local sobre una `QOffscreenSurface` | unos milisegundos, dentro de esa función | Comprueba que se puede crear un contexto 4.5 core. No dibuja nada; el renderizador nunca lo usa |
| 2 | **Contexto del viewport** | `Viewport::initializeGl()` (`src/app/viewport.cpp`), en la primera exposición de la ventana del viewport | toda la sesión (se sustituye si se pierde el dispositivo gráfico, véase más abajo) | El único contexto que dibuja. En él viven todos los objetos de GPU de la sección 6, incluidos los del HUD. Dibuja directamente en el búfer trasero de la ventana y el viewport intercambia los búferes |

```mermaid
flowchart TB
    subgraph START["Solo en el arranque"]
        C1["1 Contexto de sondeo<br/>QOffscreenSurface<br/>glGetIntegerv versión, perfil"]
    end
    subgraph RUN["Toda la sesión"]
        MW["MainWindow (QWidget, raster)<br/>widget central:<br/>createWindowContainer(viewport)"]
        VW["Viewport (QWindow)<br/>OpenGLSurface, ventana hija nativa"]
        C2["2 Contexto del viewport<br/>QOpenGLContext propiedad de Viewport<br/>Renderer: shaders, búferes, texturas,<br/>FBO HDR, de sombras y de superposición, glifos"]
        BB[("Búfer trasero<br/>framebuffer por defecto 0<br/>= FrameTarget.framebuffer")]
        WIN[["Ventana en pantalla"]]
    end
    C1 -. "se destruye antes de<br/>que exista la ventana" .-> C2
    MW --> VW
    VW -- "posee" --> C2
    C2 -- "vista principal, vistas insertadas,<br/>superposición 2D (HUD)" --> BB
    BB -- "swapBuffers (V-Sync)" --> WIN
```

- **Sin contexto de composición.** La ventana principal no tiene `QOpenGLWidget`, así que Qt
  dibuja todos los widgets con su motor raster y nunca crea un contexto OpenGL propio. La
  vista 3D es una ventana hija nativa (`QWindow` con una `OpenGLSurface`) que la ventana
  principal incrusta con `QWidget::createWindowContainer()`; el sistema de ventanas la compone
  con los widgets.
- **Sin copia fuera de pantalla.** El viewport dibuja directamente en el búfer trasero de la
  ventana (con un `QOpenGLWidget`, Qt dibujaba en un FBO y luego lo copiaba a la ventana con
  un segundo contexto compartido). Tras el fotograma el viewport llama a `swapBuffers()` y
  luego a `doneCurrent()`: el contexto solo está activo mientras se dibuja un fotograma.
- **Sin `QPainter`.** El HUD, los marcos de las vistas insertadas, la brújula y la atribución
  de los datos cartográficos los dibuja la pasada de superposición del renderizador
  (sección 18) en el mismo contexto.
- Las vistas insertadas (picture-in-picture) no añaden ningún contexto: dibujan en el mismo
  búfer trasero después de la vista principal.
- Las pruebas de integración `tests/integration/scene_render_test.cpp` y
  `hud_overlay_test.cpp` crean su propio `QOpenGLContext` fuera de pantalla con un
  `QOpenGLFramebufferObject`, de modo que allí el renderizador funciona sin ventana.

### Formatos de los contextos

Ambos contextos piden **OpenGL 4.5, core profile**. `main()` llama a
`setDefaultSurfaceFormat()` (`src/app/main.cpp:41`) antes de que exista la `QApplication`, lo
que convierte 4.5 core en el formato por defecto del proceso. El sondeo de arranque usa ese
formato por defecto; el viewport lo asigna a su ventana
(`setFormat(QSurfaceFormat::defaultFormat())`) y crea su contexto con el `requestedFormat()`
de la ventana.

| # | Contexto | Formato que pide | ¿Se comprueba? |
|---|---|---|---|
| 1 | Sondeo de arranque | `QSurfaceFormat::defaultFormat()`, asignado explícitamente (`src/app/opengl_check.cpp:42`) | **Sí.** `glGetIntegerv` lee la versión y el perfil reales. Inferior a 4.5, o no core: diálogo de error y la aplicación termina |
| 2 | Contexto del viewport | el formato por defecto, a través del formato de la ventana del viewport | **Sí, de nuevo.** `Renderer::initialize()` lee la versión y el perfil del contexto real. Si fallan, la vista 3D no se configura y se emite `glFailed` |

- **"4.5 core" significa "4.5 core o superior".** Los controladores suelen devolver la versión
  más reciente que cumple la petición: con NVIDIA o con Mesa reciente los contextos suelen ser
  **4.6 core**. Ambas comprobaciones aceptan cualquier versión desde la 4.5.
- **El indicador de depuración es la única diferencia entre ejecuciones.** Con `--gl-debug`, o
  en compilaciones Debug, el formato incluye además la opción `DebugContext`. En ambos casos es
  4.5 core.

### Ciclo de vida del contexto del viewport

El contexto pertenece al viewport, no a Qt: solo el viewport lo crea y lo destruye. Los
nombres de los objetos de GPU pertenecen a un único contexto, así que siempre que el contexto
o la superficie de la ventana desaparecen, primero se eliminan los objetos del renderizador y
después se reconstruyen.

```mermaid
stateDiagram-v2
    [*] --> SinContexto
    SinContexto --> Inicializado: primer exposeEvent, initializeGl, Renderer initialize
    Inicializado --> Listo: loadResources, shaders construidos
    Inicializado --> Fallido: error de shader, glFailed
    Listo --> Listo: UpdateRequest, renderNow, swapBuffers
    Listo --> Listo: reloadChangedShaders (Debug, cada 1 s)
    Listo --> Liberado: contexto perdido o superficie a punto de destruirse, releaseGl
    Liberado --> Inicializado: recreateContext o siguiente exposeEvent
    Listo --> [*]: destructor de Viewport, releaseGl
```

- **Dispositivo perdido.** `Viewport::makeCurrent()` comprueba `QOpenGLContext::isValid()`
  antes de cada fotograma. Con `ResetNotification`, un reinicio de la GPU (o una
  suspensión/reanudación con el controlador de NVIDIA) lo vuelve falso; entonces el viewport
  llama a `recreateContext()`: `releaseGl()`, un `QOpenGLContext` nuevo e `initializeGl()` de
  nuevo (que vuelve a emitir `glReady`).
- **Superficie destruida.** Si la ventana nativa se destruye (se cierra o cambia de padre), el
  evento de superficie de plataforma `SurfaceAboutToBeDestroyed` llega mientras la superficie
  aún existe: `releaseGl()` borra los objetos con el contexto activo sobre ella; la siguiente
  exposición los reconstruye en el mismo contexto.
- `releaseGl()` activa el contexto sobre la ventana, o sobre una `QOffscreenSurface` temporal
  si la ventana ya no tiene superficie, y después llama a `Renderer::releaseResources()`, que
  destruye el `Impl` (todos los objetos GL) y marca el renderizador como no inicializado.
- Si un contexto desapareció **sin** `releaseGl()`, `initialize()` abandona deliberadamente el
  `Impl` antiguo sin liberarlo. Borrar sus nombres en el contexto nuevo borraría los objetos
  nuevos que casualmente tuvieran los mismos números.
- `~Viewport` llama a `releaseGl()`; el contexto se destruye con el viewport.

**Las señales nunca se ejecutan dentro de un fotograma.** La simulación avanza, y se envía
`statsUpdated()`, desde una llamada encolada entre fotogramas (`scheduleFrame()`), de modo que
ningún slot se ejecuta mientras el contexto está activo. Lo comprueba la prueba de
integración `SimulationSignalsAreNotSentWhileThe3dViewPaints`. Con un `QOpenGLWidget` esto
importaba más: un widget que se repintaba en el acto podía activar el contexto de composición
de Qt en mitad de un fotograma (esto hacía fallar el controlador de NVIDIA).

## 6. Objetos de GPU y propiedad

`src/core/graphics/gl_objects.hpp` define una única plantilla, solo movible, que posee un
nombre de objeto y lo borra con el `glDelete*` adecuado:

```cpp
template <void (*Delete)(GLuint)> class Handle;   // id(), reset(), solo movible
using Buffer      = Handle<&detail::deleteBuffer>;
using VertexArray = Handle<&detail::deleteVertexArray>;
using Texture     = Handle<&detail::deleteTexture>;
using Framebuffer = Handle<&detail::deleteFramebuffer>;
using Program     = Handle<&detail::deleteProgram>;
using Shader      = Handle<&detail::deleteShader>;
```

Unas funciones fábrica crean los objetos con DSA y **almacenamiento inmutable**:

| Fábrica | Llamadas GL y estado por defecto | Se usa para |
|---|---|---|
| `createBuffer(size, data, flags)` | `glCreateBuffers`, `glNamedBufferStorage` | UBO, SSBO, búferes de vértices e índices |
| `createVertexArray()` | `glCreateVertexArrays` | VAO de terreno, objetos, superposición y vacío |
| `createTexture2D(fmt, w, h, levels = 1)` | `glCreateTextures`, `glTextureStorage2D`; filtro de reducción `LINEAR` (`LINEAR_MIPMAP_LINEAR` si `levels > 1`), de ampliación `LINEAR`, ajuste `CLAMP_TO_EDGE` | LUT, albedo lunar, HDR y superposición resueltos, atlas de glifos, profundidad sin MSAA |
| `createTexture2DMultisample(fmt, n, w, h)` | `glTextureStorage2DMultisample`, posiciones de muestra fijas | color, profundidad y profundidad-stencil con MSAA |
| `createShadowArray(size, layers)` | `glTextureStorage3D` `DEPTH_COMPONENT32F`, 1 nivel; filtro `LINEAR` (comparación 2×2 por hardware), ajuste `CLAMP_TO_BORDER` con borde 1 (iluminado), `COMPARE_REF_TO_TEXTURE`, `LEQUAL` | cascadas de sombras |
| `createFramebuffer()` | `glCreateFramebuffers` | FBO HDR, de resolución, de sombras y de superposición |

El array de ortofotos es la única textura que se crea fuera de estas fábricas
(`OrthoTextures::grow()`, sección 15), porque necesita una cadena de mipmaps sobre un array y
filtrado anisótropo.

Almacenamiento inmutable significa que un cambio de tamaño (redimensionar la ventana, cambiar
el MSAA o el tamaño de las sombras) crea un objeto **nuevo**; el antiguo se libera al
reasignar el manejador. Los búferes se dividen en tres grupos según sus indicadores de
almacenamiento:

| Indicadores | Búferes | Se actualizan con |
|---|---|---|
| `GL_DYNAMIC_STORAGE_BIT` | los cinco UBO, el SSBO de exposición, el búfer de vértices de la superposición | `glNamedBufferSubData` |
| `0` (contenido fijado al crearlos) | vértices de los bloques, el búfer de índices compartido de los bloques, vértices e índices de las mallas, el SSBO de estrellas | nunca; se sustituyen por un búfer nuevo cuando cambian los datos |
| `MAP_READ \| MAP_PERSISTENT \| MAP_COHERENT \| CLIENT_STORAGE` | `exposureReadback` (48 B, mapeado una sola vez y para siempre) | `glCopyNamedBufferSubData` desde el SSBO de exposición (sección 20) |

Todo vive en `Renderer::Impl` (`renderer.cpp:470`), así que destruir `Impl` libera todo el
estado de la GPU de una vez. `loadResources()` destruye el `Impl` anterior **antes** de crear
el nuevo: los objetos nuevos pueden reutilizar entonces los nombres antiguos, y ningún
envoltorio borra nunca un nombre que posea otro envoltorio.

## 7. Shaders

### Programas

`Renderer::loadResources()` (`renderer.cpp:693`) registra **17 programas** en una
`ShaderLibrary` y los construye todos, en el orden siguiente (el del enum `ProgramId` de
`renderer.cpp`). El primer error de compilación o de enlazado detiene el arranque: un error
de compilación indica el fichero y la línea (véase *Ficheros de inclusión*); un error de
enlazado indica el programa y cita el registro del controlador tal cual.

| Programa | Etapas | Tipo (tamaño del grupo de trabajo) | Despacho o dibujo | Pasada |
|---|---|---|---|---|
| `transmittance` | `transmittance.comp` | cómputo 8×8 | 32 × 8 grupos | LUT de la atmósfera |
| `multiscatter` | `multiscatter.comp` | cómputo 64 (un grupo por téxel; sus 64 hilos se reparten las direcciones) | 32 × 32 grupos | LUT de la atmósfera |
| `skyview` | `skyview.comp` | cómputo 8×8 | 24 × 14 grupos | LUT de la vista del cielo, cada vista |
| `sky_irradiance` | `sky_irradiance.comp` | cómputo 256 | 1 grupo | luz ambiente al SSBO de exposición |
| `sky` | `fullscreen.vert` + `sky.frag` | triángulo a pantalla completa | 3 vértices | fondo |
| `stars` | `stars.vert` + `stars.frag` | puntos desde un SSBO | `starCount` puntos | fondo, aditivo |
| `terrain` | `terrain.vert` + `terrain.frag` | rasterizado, indexado `uint16` | un dibujo por bloque | opaco |
| `water` | `water.vert` + `water.frag` | rasterizado, tira de 4 vértices | 4 vértices | opaco |
| `object` | `object.vert` + `object.frag` | rasterizado, indexado `uint32` | un dibujo por elemento | opaco y translúcido |
| `shadow_terrain` | `shadow_terrain.vert` + `shadow.frag` | rasterizado, solo profundidad | un dibujo por bloque y cascada | cascadas de sombras |
| `shadow_object` | `shadow_object.vert` + `shadow.frag` | rasterizado, solo profundidad | un dibujo por elemento y cascada | cascadas de sombras |
| `precipitation` | `precipitation.vert` + `precipitation.frag` | 6 vértices por partícula | `6 × partículas` | translúcido |
| `histogram` | `histogram.comp` | cómputo 16×16 | ⌈w/16⌉ × ⌈h/16⌉ grupos | medición (vista principal) |
| `exposure` | `exposure.comp` | cómputo 256 | 1 grupo | medición (vista principal) |
| `tonemap` | `fullscreen.vert` + `tonemap.frag` | triángulo a pantalla completa | 3 vértices | al destino |
| `overlay` | `overlay.vert` + `overlay.frag` | rasterizado, triángulos no indexados | un dibujo por comando | superposición 2D |
| `overlay_composite` | `fullscreen.vert` + `overlay_composite.frag` | triángulo a pantalla completa | 3 vértices | superposición 2D sobre el destino |

`fullscreen.vert` genera el triángulo solo a partir de `gl_VertexID` (vértices (−1, −1),
(3, −1), (−1, 3), profundidad 0) y pasa la posición normalizada del dispositivo como
`v_ndc`.

### Ficheros de inclusión

GLSL no tiene `#include`, así que `loadShaderSource()` (`src/core/graphics/shader_source.cpp`)
lo expande en la CPU. Cada etapa empieza con `#version 450`; los `#define` opcionales se
colocan después.

| Fichero de inclusión | Declara | Lo incluyen |
|---|---|---|
| `common.glsl` | `FrameUniforms` (UBO 0), `ExposureState` (SSBO 0), `PI`, `luminance()` (pesos de Rec. 709), `hash12()`, `valueNoise()`, `interleavedGradientNoise()` | todos los compute shaders, y todas las etapas de rasterizado salvo las ocho que no lo necesitan: `shadow_terrain.vert`, `shadow_object.vert`, `shadow.frag`, `precipitation.frag`, `fullscreen.vert`, `overlay.vert`, `overlay.frag`, `overlay_composite.frag` |
| `atmosphere.glsl` | `AtmosphereUniforms` (UBO 1), samplers de las LUT 0–2, transmitancia, `skyLuminance()`, `aerialPerspective()` | los cuatro compute shaders de las LUT, `sky.frag`, `stars.vert` y todas las superficies iluminadas |
| `shadow.glsl` | `ShadowUniforms` (UBO 2), `sampler2DArrayShadow` 5, `shadowVisibility()` | `terrain.frag`, `object.frag`, `water.frag`, `precipitation.vert` |
| `weather.glsl` | `WeatherUniforms` (UBO 4), nubes, niebla, `cloudShadow()`, `applyWeather()` | `sky.frag`, `stars.vert` y todas las superficies iluminadas |
| `lighting.glsl` | `LightUniforms` (UBO 3), focos, `surfaceIrradiance*()`, `finishSurface()` | `terrain.frag`, `object.frag`, `water.frag`, `precipitation.vert` |

"Todas las superficies iluminadas" significa `terrain.frag`, `object.frag`, `water.frag` y
`precipitation.vert`. El orden de inclusión es siempre `common`, `atmosphere`, `shadow`,
`weather`, `lighting`, porque cada fichero usa los anteriores.

- La directiva debe ser `#include "fichero"`, sola en su línea. Cada inclusión se expande una
  sola vez por etapa (guarda de inclusión por ruta relativa), se puede anidar hasta 16 niveles
  y no puede salir del directorio de shaders (`../` se rechaza).
- La primera directiva de una etapa debe ser `#version`; antes solo puede haber líneas en
  blanco y comentarios `//`. `loadShaderSource()` puede insertar `#define` justo después de
  `#version`, pero hoy la `ShaderLibrary` no pasa ninguno: las etapas fijan sus propios
  `#define` en el código fuente.
- El índice de fichero 0 es la propia etapa; cada fichero incluido recibe el índice siguiente
  en el orden en que aparece por primera vez. El cargador escribe `#line 1 <índice>` al
  principio de cada fichero incluido y `#line <n + 1> <índice del padre>` después de él, de
  modo que cada línea conserva su fichero y su número. Así, un error del controlador como
  `0(12)` (NVIDIA), `0:12(5)` (Mesa) o `ERROR: 0:12:` (AMD) se traduce de vuelta a
  `terrain.frag:12` o `lighting.glsl:40` mediante `mapShaderLog()` (`shader_source.cpp`).
- `precipitation.vert` define `DS_NO_FINISH_SURFACE` antes de sus inclusiones, de modo que
  `lighting.glsl` omite las funciones que usan `gl_FragCoord`.

### Recarga en caliente

En las compilaciones Debug (`NDEBUG` sin definir), `Viewport::renderScene()` llama a
`Renderer::reloadChangedShaders()` cuando han pasado más de 1000 ms desde la última
comprobación. `ShaderLibrary::reloadChanged()` compara la fecha del fichero más reciente de
cada programa (inclusiones incluidas) con la de su última construcción, y solo reconstruye esos
programas. Si una reconstrucción falla, se sigue usando el programa antiguo, el error va al
registro, la revisión se detiene en esa comprobación y ese programa no se vuelve a intentar
hasta que alguno de sus ficheros cambie de nuevo. Cualquier programa reconstruido obliga a
recalcular las LUT de la atmósfera (se reinicia `atmosphereVisibility`), sea cual sea el
programa. Las compilaciones Release nunca recargan.

### Posiciones de los uniforms

Los programas usan `layout(location = N)` explícito para los uniforms sueltos y
`layout(binding = N)` para los bloques y los samplers. El lado C++ los fija con
`glProgramUniform*` (DSA): sin `glGetUniformLocation` y sin enlazar un programa solo para
asignar un valor. Las posiciones son propias de cada programa; dos etapas de un mismo programa
que usen la misma posición deben declarar el mismo uniform.

| Programa | Posición → uniform (lo asigna `renderer.cpp`) |
|---|---|
| `terrain` | 0 `u_chunkOrigin` vec3 · 1 `u_spacing` · 2 `u_extentRel` vec4 · 3 `u_cameraPos` vec3 (frag) · 4 `u_chunkSize` · 5 `u_orthoOn` int (frag) · 6 `u_orthoSlots[16]` vec4 (frag) |
| `shadow_terrain` | 0 `u_chunkOrigin` · 1 `u_spacing` · 2 `u_extentRel` · 5 `u_lightClip` mat4 |
| `object` | 0 `u_model` mat4 · 4 `u_normal` mat3 · 7 `u_tint` vec4 (frag) · 8 `u_emissiveScale` (frag) |
| `shadow_object` | 0 `u_model` · 5 `u_lightClip` |
| `water` | 0 `u_rectRel` vec4 · 3 `u_cameraPos` vec3 (frag) |
| `exposure` | 0 `u_dt` · 1 `u_manual` int · 2 `u_manualEv` · 3 `u_compensation` · 4 `u_reset` int · 5 `u_resetEv` |
| `tonemap` | 0 `u_offset` ivec2 · 1 `u_whiteBalance` mat3 · 2 `u_lens` vec2 (humedad, tiempo) |
| `overlay` | 0 `u_size` vec2 (vert) · 1 `u_atlasSize` · 2 `u_text` int · 3 `u_distance` vec2 |
| los demás | ninguno: todo llega por los bloques uniform |

## 8. Coordenadas y precisión

En la CPU las posiciones del mundo son `double` (`glm::dvec3`). Los terrenos pueden medir
decenas de kilómetros, y un `float` a 40 km tiene un paso de unos 4 mm, lo que hace temblar la
imagen. Por eso **todo lo que se envía a la GPU es relativo a la cámara**, con la resta hecha
en double:

```
 CPU (double)                                   GPU (float)
 ─────────────────────────────────────────      ───────────────────────────────
 origen bloque (412 345.25, 0, 87 120.5) ┐
 cámara       (412 300.00, 85.0, 87 100.0)├──►  u_chunkOrigin = (45.25, −85.0, 20.5)
                                          ┘
 item.position − cámara  → columna 3 de la matriz de modelo (modelMatrix(), renderer.cpp)
 posición del foco − cámara                         (LightUniforms.posRange)
 base/cima de nube − camera.y, deriva − camera.xz   (WeatherUniforms)
 rectángulo de la extensión − cámara                (u_extentRel)
```

Consecuencias:

- `u_viewProj` solo contiene la rotación y la proyección; la cámara está siempre en el origen.
  Los vertex shaders calculan `gl_Position = u_viewProj * vec4(rel, 1)`.
- Los valores que crecen sin límite se reducen antes de convertirlos: el tiempo de animación
  `fmod(t, 3600)` (en `FrameUniforms.misc.x`, en `u_lens.y` del mapeo de tonos y en
  `WeatherUniforms.precipOffset.w`), y el desplazamiento de la precipitación
  `fmod(offset, 24 m)` (`kPrecipitationBoxM`).
- **Una excepción deliberada:** `terrain.frag` y `water.frag` reciben la posición absoluta de
  la cámara como un float `u_cameraPos` (posición 3). Solo la usan como semilla del ruido de
  detalle, donde unos milímetros de error no se ven; ni las posiciones, ni las normales, ni la
  profundidad dependen de ella.
- La extensión del terreno se envía como un rectángulo relativo a la cámara, `u_extentRel`; un
  terreno sin límites envía ±10⁹ m.
- Los ejes del mundo son: y hacia arriba; x hacia el este y z hacia el sur del origen del
  terreno (véase [TERRAIN.md](TERRAIN.md)).

## 9. Profundidad Z invertida

La escena usa **Z invertida con plano lejano en el infinito**:

| Ajuste | Valor |
|---|---|
| Control de recorte | `glClipControl(GL_LOWER_LEFT, GL_ZERO_TO_ONE)` durante las pasadas de sombras y de escena |
| Proyección | `profundidad = near / −z_vista`: 1 en el plano cercano, → 0 en el infinito (`Camera::projection()`, `camera.cpp:65`); elementos de la matriz `p[3][2] = near`, `p[2][3] = −1` |
| Plano cercano | `Camera::nearM`, por defecto 0.1 m; campo de visión vertical por defecto 60° |
| Profundidad de borrado | 0 (lejos) |
| Prueba de profundidad | `GL_GREATER` |
| Formato de profundidad | `GL_DEPTH_COMPONENT32F` |
| Descarte por frustum | 5 planos (izquierdo, derecho, inferior, superior, cercano) a partir de `u_viewProj`; no hay plano lejano (`Frustum`, `camera.cpp`) |

```
 profundidad
 1.0 ┤█ plano cercano
     │ █
     │  ██
     │    ███                 Los valores float son más densos cerca de 0, que es
     │       █████            donde caen las distancias lejanas: la precisión relativa
     │            ████████    se mantiene casi constante desde 0.1 m hasta el horizonte.
 0.0 ┼─────────────────────█████████████████████████────► distancia (∞)
```

Con un búfer de profundidad en coma flotante esto mantiene la precisión en todo el rango. El
cielo y las estrellas se dibujan a profundidad 0 (infinito), el cielo con `GL_GEQUAL` para que
solo rellene los píxeles donde no se dibujó nada. Tras la escena, el renderizador devuelve el
control de recorte a `GL_NEGATIVE_ONE_TO_ONE`, el valor por defecto, que usan el mapeo de tonos
y la superposición 2D (ninguno de los dos prueba la profundidad). Los mapas de sombras usan
profundidad normal (`GL_LESS`, borrada a 1), también con `ZERO_TO_ONE`, de modo que una
profundidad 0 en el espacio de la luz es el lado de la cascada que mira a la luz. El
`Renderer::renderFrame(target)` que solo borra (sin recursos cargados) también borra la
profundidad a 0.

## 10. Puntos de enlace: bloques uniform, búferes de almacenamiento, texturas

Los puntos de enlace son fijos. Todos los shaders que incluyen un bloque usan el mismo punto,
así que los búferes se enlazan una vez por vista y siguen enlazados en todas las pasadas.

```mermaid
flowchart LR
    subgraph UBO["Búferes uniform (std140)"]
        U0["0 FrameUniforms<br/>352 B"]
        U1["1 AtmosphereUniforms<br/>96 B"]
        U2["2 ShadowUniforms<br/>256 B"]
        U3["3 LightUniforms<br/>528 B"]
        U4["4 WeatherUniforms<br/>256 B"]
    end
    subgraph SSBO["Búferes de almacenamiento (std430)"]
        S0["0 ExposureState, 1072 B<br/>exposición, EV100, irradiancia,<br/>histograma[256]"]
        S1["1 Stars<br/>StarInstance[], 32 B cada una"]
    end
    subgraph TEX["Unidades de textura"]
        T0["0 LUT de transmitancia<br/>256x64 RGBA32F"]
        T1["1 LUT de dispersión múltiple<br/>32x32 RGBA32F"]
        T2["2 LUT de vista del cielo<br/>192x108 RGBA32F"]
        T3["3 albedo lunar<br/>R16F, mipmaps"]
        T4["4 HDR resuelto<br/>RGBA16F"]
        T5["5 array de mapas de sombras<br/>DEPTH32F x3"]
        T6["6 array de ortofotos<br/>SRGB8_ALPHA8"]
        T7["7 atlas de glifos<br/>R8 distancia con signo"]
        T8["8 superposición resuelta<br/>RGBA8, premultiplicada"]
    end
    subgraph IMG["Unidades de imagen (escritura desde cómputo)"]
        I0["0 LUT que se está escribiendo"]
    end
```

Cada bloque tiene un reflejo en C++ en `renderer.cpp` (las estrellas: `sky_model.hpp`).
`FrameUniforms`, `ShadowUniforms`, `LightUniforms`, `WeatherUniforms` y `StarInstance` llevan
un `static_assert` sobre su tamaño, de modo que un campo añadido en un lado y no en el otro se
detecta al compilar; `AtmosphereUniforms` (seis `vec4`) y `ExposureHeader` no lo llevan. Todos
los miembros de un UBO son `vec4`, `mat4` o arrays de ellos, así que las disposiciones std140 y
C++ coinciden sin que intervenga ninguna regla de relleno. El lado GLSL lleva un comentario que
nombra la estructura C++.

| Bloque | Reflejo en C++ | Campos principales | Se escribe |
|---|---|---|---|
| `FrameUniforms` (352 B) | `FrameUniforms` (`renderer.cpp:144`) | `viewProj`, `invViewProj`, `equatorialToWorld`; dirección + lux, color + radio angular del Sol y de la Luna; dirección Luna → Sol + luminancia del disco; norte lunar; `viewport` (w, h, 1/w, 1/h); `camera` (y del mundo, altitud AMSL en km, altitud del origen en m, `tan(fovY/2)`); `misc` (tiempo, luminancia del cielo nocturno, fracción iluminada de la Luna, tamaño de las estrellas en px); `water` (nivel, activada) | cada vista |
| `AtmosphereUniforms` (96 B) | `AtmosphereUniforms` | dispersión y extinción de Rayleigh y de Mie (a partir de la visibilidad), ozono, radios, albedo del suelo (véase la sección 13) | cuando la visibilidad cambia más de un 0.5 % + 1 m; se enlaza al punto 1 en cada vista |
| `ShadowUniforms` (256 B) | `ShadowUniforms` | 3 matrices de la luz; `far` (xyz: fin de cada cascada en m, w: 1 si están activas); `texel` (xyz: tamaño del téxel en m, w: emisor 0 = Sol, 1 = Luna); `forward` (dirección de vista de la cámara); `depthRange` (xyz: rango de profundidad de cada cascada en m, al menos 1) | cada vista |
| `LightUniforms` (528 B) | `LightUniforms` | `count.x`; hasta `kMaxSpotLights` = 8 focos: posición − cámara + alcance, dirección + coseno exterior, color lineal + intensidad en cd, coseno interior | cada vista |
| `WeatherUniforms` (256 B) | `WeatherUniforms` | 3 capas de nubes (base/cima − y de la cámara, extinción, cobertura; desplazamiento del ruido, frecuencia, umbral; suavidad, tipo); luz (factor del cielo, directa/difusa, fracción despejada, número de capas); niebla (cima − y de la cámara, extinción, visibilidad); viento (dirección xz, velocidad); superficie (humedad, espesor de nieve, lux de los relámpagos); precipitación (tipo 0–4, intensidad en mm/h, tamaño de la caja, partículas; desplazamiento + tiempo; velocidad relativa a la cámara + obturación de 1/30 s) | cada vista |
| `ExposureState` (48 B + 1 KiB) | `ExposureHeader` + 256 `uint` | `e_exposure` (preexposición), `e_ev100`, `e_avgLuminance`, relleno, `e_skyIrradiance` (vec4), `e_groundIrradiance` (vec4), `e_histogram[256]` | la GPU: `sky_irradiance.comp`, `histogram.comp`, `exposure.comp`. Al cargar se inicializa a EV100 = 12 |
| `Stars` | `StarInstance[]` (`sky_model.hpp`) | dirección ecuatorial aparente + iluminancia en lux, color lineal + magnitud visual | cuando cambia `starsVersion` (búfer nuevo) |

`e_groundIrradiance` está declarado, pero hoy ningún shader lo escribe ni lo lee; vale siempre
0.

## 11. Formatos de vértice

Las disposiciones de vértices se fijan una sola vez en `loadResources()` con
`glVertexArrayAttribFormat` y el punto de enlace 0. Cada dibujo solo cambia el búfer con
`glVertexArrayVertexBuffer` (y `glVertexArrayElementBuffer` para los objetos).

**`TerrainVertex`, 16 bytes** (`src/core/terrain/include/ds/terrain/chunk.hpp:94`):

```
 byte  0         4       6       8               12              16
       ┌─────────┬───────┬───────┬───────┬───────┬───┬───┬───┬───┐
       │ altura  │   u   │   v   │  nx   │  nz   │ g │ r │ s │ w │
       │ float   │ u16   │ u16   │ snorm16 x 2   │ unorm8 x 4    │
       └─────────┴───────┴───────┴───────┴───────┴───┴───┴───┴───┘
 loc     0         1 (vec2, sin normalizar) 2 (octaédrica) 3 hierba roca arena nieve
```

Solo se guarda la altura. El vertex shader reconstruye x y z a partir de la posición en la
rejilla: `xz = u_chunkOrigin.xz + (u, v) * u_spacing`, limitada a la extensión del terreno. La
normal está codificada en forma octaédrica y se decodifica en `terrain.vert`. Todos los
bloques comparten **un único búfer de índices** (`uint16`, construido por
`terrain::buildChunkIndices(gridSize)`) para la rejilla y los faldones: los 4 × gridSize
vértices adicionales que cuelgan bajo los bordes del bloque y ocultan las grietas entre
bloques vecinos.

Con *n* = `gridSize` (por defecto 129):

| Magnitud | Fórmula | n = 129 |
|---|---|---|
| Vértices por bloque | n² + 4n | 17 157 (274 512 B) |
| Índices (compartidos) | 6 (n − 1)² + 24 (n − 1) | 101 376 (202 752 B) |
| Triángulos por dibujo de bloque | índices / 3 | 33 792 |

Los índices `uint16` limitan la rejilla a n² + 4n ≤ 65 536, es decir, n ≤ 254. El búfer de
índices se reconstruye, y se descarta la copia en GPU de todos los bloques, cuando cambia
`gridSize` (`ensureChunkIndices()`).

**`MeshVertex`, 44 bytes** (`src/core/graphics/include/ds/graphics/mesh.hpp:21`):

```
 byte  0              12             24                     40     44
       ┌──────────────┬──────────────┬──────────────────────┬──────┐
       │ posición vec3│ normal vec3  │ color vec4 (rgba)    │ emis │
       └──────────────┴──────────────┴──────────────────────┴──────┘
 loc     0              1              2                      3
```

Los índices son `uint32`. El agua, el cielo, el mapeo de tonos, la composición de la
superposición y la precipitación no tienen búfer de vértices: enlazan un VAO vacío y calculan
las posiciones a partir de `gl_VertexID`.

**`Overlay::Vertex`, 20 bytes** (`src/core/graphics/include/ds/graphics/overlay.hpp`):

```
 byte  0              8              16              20
       ┌──────────────┬──────────────┬───┬───┬───┬───┐
       │ posición vec2│ téxel atlas  │ r │ g │ b │ a │
       │ unid. superp.│ vec2 (texto) │ unorm8 x 4    │
       └──────────────┴──────────────┴───┴───┴───┴───┘
 loc     0              1              2 (sRGB, alfa directo)
```

Los vértices de la superposición no están indexados: cada forma es una lista de triángulos,
que se sube en cada fotograma a un único búfer `GL_DYNAMIC_STORAGE_BIT` que crece según haga
falta. Las posiciones están en unidades de superposición (píxeles lógicos de Qt);
`overlay.vert` las pasa al espacio de recorte con `u_size`, de modo que la relación de píxeles
del dispositivo nunca llega a los datos de vértices.

| VAO | Atributos (posición: cantidad × tipo, ¿normalizado?, desplazamiento) | Paso |
|---|---|---|
| `terrainVao` | 0: 1 × float · 1: 2 × `GL_UNSIGNED_SHORT`, sin normalizar (columna, fila), 4 · 2: 2 × `GL_SHORT`, normalizado, 8 · 3: 4 × `GL_UNSIGNED_BYTE`, normalizado, 12 | 16 B |
| `objectVao` | 0: 3 × float, 0 · 1: 3 × float, 12 · 2: 4 × float, 24 · 3: 1 × float, 40 | 44 B |
| `overlayVao` | 0: 2 × float, 0 · 1: 2 × float, 8 · 2: 4 × `GL_UNSIGNED_BYTE`, normalizado, 16 | 20 B |
| `emptyVao` | ninguno | — |

El búfer de elementos de `terrainVao` se fija una vez por tamaño de rejilla; el de
`objectVao` cambia con cada dibujo de objeto.

## 12. Una vista, pasada a pasada

`Renderer::renderFrame(target, input)` dibuja la vista principal; `renderInset()` dibuja una
vista insertada. Ambas llaman a `renderView()` (`renderer.cpp:1108`). Este es el orden
completo del trabajo de GPU de una vista. `renderFrame()` además incrementa el contador de
fotogramas (que se usa para la liberación) y reinicia las estadísticas; `renderInset()` no
hace ninguna de las dos cosas, así que las llamadas de dibujo de una vista insertada se suman
a las del fotograma.

```mermaid
flowchart LR
    subgraph S1["1 Uniforms"]
        direction TB
        A1["FrameUniforms al UBO 0<br/>enlaza UBO 0, 1, SSBO 0"] --> A2["LightUniforms<br/>al UBO 3"] --> A3["WeatherUniforms<br/>al UBO 4"]
    end
    subgraph S2["2 Atmósfera (cómputo)"]
        direction TB
        B1["transmittance +<br/>multiscatter<br/>si cambió la visibilidad"] --> B2["skyview.comp<br/>LUT de vista del cielo"] --> B3["sky_irradiance.comp<br/>al SSBO 0"]
    end
    subgraph S3["3 Sombras x3"]
        direction TB
        C1["ShadowUniforms<br/>al UBO 2"] --> C2["por cascada:<br/>borrar a 1,<br/>bloques de terreno,<br/>objetos opacos"]
    end
    subgraph S4["4 Escena HDR"]
        direction TB
        D1["borrado: negro,<br/>profundidad 0"] --> D2["bloques de terreno"] --> D3["objetos opacos"] --> D4["cuadrilátero de agua"] --> D5["triángulo del cielo"] --> D6["estrellas"] --> D7["objetos<br/>translúcidos"] --> D8["lluvia, nieve"]
    end
    subgraph S5["5 Posproceso"]
        direction TB
        E1["resolución MSAA<br/>(blit)"] --> E2["histogram.comp<br/>(vista principal)"] --> E3["tonemap.frag<br/>al búfer trasero"] --> E4["exposure.comp<br/>(vista principal)"]
    end
    S1 --> S2 --> S3 --> S4 --> S5
```

El mismo orden como cronología de framebuffers:

```
 FBO de sombras 0..2     FBO escena HDR (MSAA)     FBO resolución  búfer trasero
 array DEPTH32F          RGBA16F + DEPTH32F        RGBA16F         RGBA8
 ┌──────────────┐        ┌───────────────────┐     ┌─────────┐     ┌─────────┐
 │ cascada 0    │        │ terreno, objetos, │     │         │     │ tonos   │
 │ cascada 1    │ ─────► │ agua, cielo, estr.│ ──► │resuelto │ ──► │ mapea-  │
 │ cascada 2    │        │ translúcido, lluv.│     │         │     │ dos     │
 └──────────────┘        └───────────────────┘     └────┬────┘     └────▲────┘
        ▲                                               │               │
  cómputo: LUT                              histograma ◄┘               │
                                                 │                      │
                                     exposición ◄┘──► SSBO 0 ───────────┘
                                                       (e_exposure)
```

Detalles del orden que los diagramas omiten:

- **Las unidades de textura se enlazan por el camino** y siguen enlazadas: las unidades 0–1
  (transmitancia, dispersión múltiple) y 2 (vista del cielo) durante el paso de atmósfera, la
  3 (albedo lunar) después de él, la 5 (array de sombras) tras la pasada de sombras, la 6
  (array de ortofotos) en cada bloque y la 4 (HDR resuelto) tras la resolución.
- **La pasada de sombras también sube bloques.** Recorre todos los bloques del streamer (no
  solo los visibles: un bloque fuera de la vista puede proyectar sombra dentro de ella) y llama
  a `chunkFor()`, así que un bloque puede subirse a la GPU por primera vez ahí.
- **La pasada de terreno tiene dos bucles.** El primero descarta los bloques contra el frustum
  y sube los visibles; después se ordenan del más cercano al más lejano y
  `OrthoTextures::prepare()` planifica y sube las imágenes de toda la vista de una vez; el
  segundo bucle dibuja, empezando por el bloque más cercano.
- **Las vistas insertadas repiten casi todo.** Para su propia cámara, una vista insertada
  vuelve a escribir los bloques uniform, recalcula la LUT de vista del cielo y la irradiancia
  del cielo, y dibuja sus propias cascadas de sombras en el mismo mapa de sombras. Solo se
  salta el histograma, la actualización de la exposición y la liberación de bloques. Las LUT
  de transmitancia y de dispersión múltiple se comparten, porque la visibilidad es la misma.
- **La liberación** (`evictChunks()`) solo se ejecuta al final de la vista principal.

## 13. Tablas de consulta de la atmósfera

El cielo sigue a Hillaire (EGSR 2020) con la parametrización de la transmitancia de Bruneton
(`assets/shaders/atmosphere.glsl`). Tres LUT se calculan con compute shaders en texturas
`RGBA32F`, se escriben con `glBindImageTexture` en la unidad de imagen 0 y después se leen
como texturas.

```mermaid
flowchart LR
    VIS["weather.aerosolVisibilityM"] --> AU["atmosphereFor()<br/>Koschmieder: Mie = 3.912/V - Rayleigh"]
    AU --> UBO1[("UBO 1")]
    UBO1 --> TR["transmittance.comp<br/>256x64<br/>T(r, mu)"]
    TR -- "unidad 0" --> MS["multiscatter.comp<br/>32x32<br/>Psi_ms(r, mu_s)"]
    TR -- "unidad 0" --> SV
    MS -- "unidad 1" --> SV["skyview.comp<br/>192x108<br/>L(acimut, cenit)<br/>para esta cámara"]
    SV -- "unidad 2" --> IR["sky_irradiance.comp<br/>16x16 celdas del hemisferio<br/>-> e_skyIrradiance"]
    SV -- "unidad 2" --> USE["sky.frag, aerialPerspective,<br/>reflejos del suelo mojado"]
    IR --> SS[("SSBO 0")]
    SS --> USE2["luz difusa del terreno,<br/>objetos, agua, nieve"]
```

| LUT | Tamaño | Se recalcula | Coste |
|---|---|---|---|
| Transmitancia | 256 × 64 | cuando la visibilidad cambia más de un 0.5 % + 1 m, o tras recargar un shader | 1 despacho |
| Dispersión múltiple | 32 × 32 | junto con la transmitancia | 1 despacho (32 × 32 grupos) |
| Vista del cielo | 192 × 108, el acimut se repite (`GL_REPEAT`) | en cada vista (cambian el Sol, la Luna y la altura de la cámara) | 1 despacho |
| Irradiancia del cielo | 1 vec4 en el SSBO 0 | en cada vista | 1 grupo de 256, reducción en paralelo en memoria compartida |

Las tres LUT son `RGBA32F`, con filtrado lineal y ajuste al borde (la vista del cielo se
repite en acimut): 610 304 B en total. Se escriben con enlaces de imagen `GL_WRITE_ONLY` y se
leen mediante los samplers 0–2.

`atmosphereFor(visibilidad)` (`renderer.cpp:284`) rellena `AtmosphereUniforms` (longitudes en
km):

| Campo | Valor |
|---|---|
| `rayleigh` | `kRayleighExtinctionPerKm` (rgb), altura de escala 8 km |
| `mie` | dispersión = 0.9 × extinción de los aerosoles (gris), altura de escala 1.2 km |
| `mieExt` | extinción de los aerosoles `aerosolExtinctionPerKm(visibilidad)` (Koschmieder 3.912 / V menos la parte de Rayleigh), asimetría de fase g = 0.8 |
| `ozone` | absorción máxima (0.650, 1.881, 0.085) × 10⁻³ km⁻¹ a 25 km |
| `radii` | suelo 6360 km, techo de la atmósfera 6460 km, semianchura del perfil triangular del ozono 15 km |
| `ground` | albedo 0.15 (gris) |

`sky_irradiance.comp` integra la LUT de vista del cielo sobre el hemisferio superior en
16 × 16 celdas uniformes en cos θ y en φ, pondera cada una por cos θ y suma π × la luminancia
de fondo del cielo nocturno (`u_misc.y`, teñida con (0.8, 0.9, 1.1)). El resultado va a
`e_skyIrradiance`, en lux.

## 14. Mapas de sombras en cascada

El **Sol** proyecta sombras mientras está más de ~1° por encima del horizonte
(`direction.y > 0.02`); si no, lo hace la **Luna** si está sobre el horizonte; si no, no hay
sombras. `computeShadowCascades()` (`src/core/graphics/shadow_cascades.cpp`) construye
3 cascadas.

```
  cámara ──►  0 ─────── 25 m ────────── 120 m ─────────────────── 600 m
              │ cascada 0 │  cascada 1   │        cascada 2         │ sin sombra
              └───────────┴──────────────┴──────────────────────────┘
               téxeles más finos                 más bastos (se desvanece en el último 10 %)
```

Los cortes son `kDefaultShadowSplitsM` = {25, 120, 600} m (`shadow_cascades.hpp`), y la primera
cascada empieza en el plano cercano de la cámara (0.1 m). Para cada tramo, la CPU (en double)
calcula una esfera envolvente, redondea su radio hacia arriba a 1/16 m (para que el tamaño del
téxel no cambie al girar la cámara) y ajusta su centro a téxeles enteros en coordenadas de la
luz fijas al mundo (para que los bordes de las sombras no se arrastren al mover la cámara). El
rango de profundidad es la esfera más 50 m por detrás, alejándose de la luz (`depthExtraM`),
para los receptores. El resultado es una matriz ortográfica de la luz que pasa de posición
relativa a la cámara al espacio de recorte de la luz (xy −1…1, profundidad 0 en el lado de la
luz … 1). El téxel de una cascada mide `2 × radio / tamaño`. Con el campo de visión por
defecto de 60°, una ventana 16:9 y 2048 téxeles, los radios son de unos 29, 141 y 706 m, así
que los téxeles miden unos 3 cm, 14 cm y 0.7 m.

En la GPU:

| Elemento | Valor |
|---|---|
| Textura | un único `GL_TEXTURE_2D_ARRAY`, `DEPTH_COMPONENT32F`, 3 capas, 512–4096 téxeles (Ajustes, por defecto 2048; `setSettings()` limita a ese rango) |
| Framebuffers | uno por capa, `glNamedFramebufferTextureLayer`, búferes de dibujo y de lectura `GL_NONE` |
| Estado | `ZERO_TO_ONE`, `GL_LESS`, borrado a 1, `GL_DEPTH_CLAMP` (los emisores situados delante del tramo siguen proyectando sombra), `glPolygonOffset(1.5, 2)`, sin descarte de caras, sin mezcla |
| Emisores | bloques de terreno cuya caja relativa a la cámara puede caer dentro de la cascada (`boxInCascade()`: xy se solapa con −1…1, no está entera más allá de la profundidad 1); objetos opacos con `castsShadow` (las mallas translúcidas nunca proyectan sombra) |
| Elección de cascada | por la distancia en la dirección de vista `dot(rel, s_forward)` comparada con `s_far` |
| Muestreo | `sampler2DArrayShadow` con `GL_COMPARE_REF_TO_TEXTURE`, `LEQUAL`: comparación 2×2 por hardware, más PCF 3×3 en `shadow.glsl` (9 muestras, separadas un téxel) |
| Sesgo | desplazamiento según la normal `texel × (1.5 + 2 (1 − n·l))` (mayor con luz rasante) + sesgo de profundidad `0.5 × texel / depthRange` (medio téxel en unidades de profundidad) |
| Desvanecimiento | `smoothstep(0.9 × 600 m, 600 m)`: las sombras se desvanecen en el último 10 % de la cascada 2 |

Cuando las sombras están desactivadas (Ajustes) o ninguna luz proyecta sombra,
`ShadowUniforms.far.w` vale 0 y `shadowVisibility()` devuelve 1 sin muestrear. La unidad 5
sigue teniendo una textura válida: el mapa de 1 × 1 que crea `loadResources()`, o el último
mapa que se dibujó.

## 15. Bloques de terreno y texturas de ortofoto

### Bloques

`TerrainStreamer::update()` entrega al renderizador una lista de
`shared_ptr<const ChunkMesh>` construidos por hilos de trabajo ([TERRAIN.md](TERRAIN.md)). El
renderizador sube cada uno la primera vez que lo ve, usando como clave la dirección de la
malla:

```mermaid
flowchart TB
    ST["TerrainStreamer::update()<br/>(hilo GUI)"] -- "span de shared_ptr ChunkMesh" --> RV["renderView"]
    RV --> CULL{"frustum.intersects<br/>(caja + caída de faldones)?"}
    CULL -- no --> CNT["chunksCulled++"]
    CULL -- sí --> CF["chunkFor(mesh)"]
    CF --> MAP{"¿en el mapa chunks?"}
    MAP -- no --> UP["createBuffer(vértices)<br/>inmutable, indicadores 0"]
    MAP -- sí --> KEEP["lastFrame = frame"]
    UP --> KEEP
    KEEP --> DRAW["u_chunkOrigin, u_spacing, u_chunkSize<br/>ranuras de ortofoto<br/>glVertexArrayVertexBuffer<br/>glDrawElements (índices u16 compartidos)"]
```

- El mapa guarda una copia del `shared_ptr`, de modo que la dirección usada como clave no
  puede reutilizarse mientras exista la copia en la GPU.
- La caja de descarte baja por debajo del punto más bajo del bloque
  `2 × espaciado + 5 % del rango de alturas + 220 m`, para incluir los faldones y las paredes
  exteriores de un terreno limitado.
- Los bloques y las mallas que no se dibujan durante más de 240 fotogramas
  (`kChunkKeepFrames`, unos 4 s a 60 Hz) los libera `evictChunks()`. La caché de CPU del
  streamer puede reconstruirlos.
- Un cambio del tamaño de la rejilla (espaciado de la malla) reconstruye el búfer de índices
  compartido y descarta todos los bloques.

### Teselas de ortofoto

Las imágenes aéreas se guardan en **un único** `GL_TEXTURE_2D_ARRAY` de `GL_SRGB8_ALPHA8` con
mipmaps y filtrado anisótropo de hasta 8× (`src/core/graphics/ortho_textures.cpp`). Cada
bloque está cubierto por 4 × 4 teselas (`kOrthoTilesPerChunk`). Cada tesela ocupa una capa.

| Elemento | Valor |
|---|---|
| Tesela | 256 × 256 px por defecto (`kOrthoTilePx`; la opción `tilePx` de la fuente), cadena completa de mipmaps (9 niveles) construida en la CPU y subida nivel a nivel: sin `glGenerateMipmap` |
| Bytes por capa | 349 524 B (≈ 341 KiB) para 256 px, mipmaps incluidos |
| Filtrado | `LINEAR_MIPMAP_LINEAR`, `CLAMP_TO_EDGE`, anisotropía min(máximo del controlador, 8) cuando el controlador ofrece `GL_MAX_TEXTURE_MAX_ANISOTROPY` (core desde 4.6) |
| Capacidad | empieza en 32 capas y se duplica hasta min(`GL_MAX_ARRAY_TEXTURE_LAYERS`, presupuesto / bytes por capa). El valor por defecto de 1 GiB permite 3072 capas de 256 px; los controladores suelen permitir 2048, que pasa a ser el límite (≈ 716 MB) |
| Crecimiento | un array nuevo, más grande; las capas antiguas se copian con `glCopyImageSubData`, todos los niveles de mipmap |
| Subidas | como mucho 16 por fotograma (`kUploadsPerFrame`), contando las resubidas de teselas reconstruidas con más datos |
| Sustitución | hasta 3 niveles de antecesores (`kOrthoAncestorLevels`) |
| Ajuste al presupuesto | cada vista de un fotograma recibe una parte de las capas: la vista principal (la primera) 3/4, lo que deja sitio a las vistas insertadas y a los fotogramas siguientes; cada vista insertada, la mitad de lo que dejaron las vistas anteriores. `prepare()` sube `levelBias` hasta que las teselas de la vista y sus antecesores caben en su parte (las teselas que ya usa una vista anterior del fotograma no cuentan); una vista nunca sube teselas más allá de su parte |
| Orden de subida | en `prepare()`, primero el nivel más basto y después los más finos; dentro de un nivel, del bloque más cercano al más lejano; `slotsFor()` nunca sube nada |

```mermaid
flowchart TB
    BF["beginFrame(streamer, frame)<br/>streamer nuevo -> olvida todas las teselas,<br/>conserva el array"] --> PR["prepare(bloques visibles, el más cercano primero)<br/>¿teselas + sustitutas por encima de la parte de la vista? -> levelBias++<br/>(teselas más bastas en todas partes)"]
    PR --> MK["marcar como usadas en este fotograma<br/>las teselas residentes de todos los niveles"]
    MK --> LV["para cada nivel, el más basto primero,<br/>cada tesela de la más cercana a la más lejana"]
    LV --> RES{"¿tesela construida,<br/>residente y al día?"}
    RES -- "no residente, subidas < 16" --> FREE{"¿capa libre?"}
    RES -- "residente, reconstruida desde entonces" --> UPL
    FREE -- sí --> UPL["glTextureSubImage3D, cada mipmap"]
    FREE -- "no: crecer x2 hasta presupuesto / GL_MAX_ARRAY_TEXTURE_LAYERS" --> GROW["array nuevo,<br/>glCopyImageSubData de las capas antiguas"]
    FREE -- "no: lleno" --> LRU["liberar la tesela usada hace más tiempo<br/>que no haga falta en este fotograma"]
    GROW --> UPL
    LRU --> UPL
    UPL --> LV
    RES -- "sí, o 16 subidas alcanzadas" --> SF["slotsFor(bloque) para cada bloque dibujado:<br/>tesela residente más fina o antecesor<br/>ranura = (capa, escala, desplazamiento)"]
    SF --> SH["u_orthoSlots[16] (posición 6)<br/>unidad de textura 6"]
```

Un cambio del presupuesto de memoria (Ajustes) descarta el propio array (`setBudget()` →
`clear()`); también lo hace una tesela de otro tamaño en píxeles.

**Ranuras.** `slotsFor()` rellena 16 `vec4`, uno por tesela del bloque, fila a fila (z y luego
x): `(capa, escala, desplazamientoX, desplazamientoZ)`. Una tesela residente del nivel buscado
da `(capa, 1, 0, 0)`; un antecesor *m* niveles más arriba da `escala = 2⁻ᵐ` y el
desplazamiento del hijo dentro de él; la capa −1 significa que esa tesela no tiene imagen.
`u_orthoOn` vale 0 cuando el bloque no tiene ninguna ranura, y entonces el terreno usa solo sus
materiales procedurales.

`terrain.frag` lee la ranura de la celda del fragmento y muestrea con `textureGrad`, usando las
derivadas de la posición continua en el bloque, de modo que la elección del mipmap no deja
costuras en los bordes de las teselas. La imagen se premultiplica por su cobertura y se mezcla
sobre los materiales procedurales, así que el borde de un conjunto de datos se difumina
suavemente. El fotograma nunca espera a las imágenes: las teselas que faltan muestran un
antecesor más borroso y se van definiendo en los fotogramas siguientes. Como los niveles más
bastos se suben primero, unas pocas subidas dan a cada bloque visible una imagen sustituta,
incluso justo después de que la cámara gire hacia un terreno cuyas teselas se habían liberado.

## 16. Objetos, agua, cielo, estrellas y precipitación

| Pasada | Geometría | Detalles destacables en la GPU |
|---|---|---|
| **Objetos** (`object.vert/.frag`) | triángulos `MeshVertex` indexados, de los `DrawItem` (vehículos, elementos, plataforma de despegue) | matriz de modelo relativa a la cámara (posición 0), matriz de normales (4), tinte (7), escala emisiva (8). Las mallas se guardan en caché por dirección, como los bloques. Primero las mallas opacas; las translúcidas (discos de las hélices) después, con mezcla alfa |
| **Agua** (`water.vert/.frag`) | `GL_TRIANGLE_STRIP` de 4 vértices, sin búfer | rectángulo alrededor de la cámara (`waterRadiusM`, por defecto 40 km), recortado al terreno salvo que el agua vaya más allá; sin descarte de caras para que también se vea desde abajo |
| **Cielo** (`fullscreen.vert` + `sky.frag`) | un triángulo que cubre la pantalla, a partir de `gl_VertexID` | `GL_GEQUAL`, sin escritura de profundidad: solo se dibuja donde la profundidad sigue siendo 0. El rayo de vista sale de `u_invViewProj`. LUT de vista del cielo, disco solar con oscurecimiento del limbo, disco lunar con su fase, textura de albedo lunar y luz cenicienta, resplandor del cielo nocturno, y luego nubes y niebla por ray marching |
| **Estrellas** (`stars.vert/.frag`) | `glDrawArrays(GL_POINTS, 0, starCount)`, el `gl_VertexID` de cada estrella lee el SSBO 1 | `equatorialToWorld` gira el catálogo al cielo de la fecha. La atmósfera, las nubes, la niebla y el disco lunar atenúan u ocultan cada estrella. `gl_PointSize` según los ajustes, profundidad 0, mezcla aditiva `ONE, ONE` |
| **Precipitación** (`precipitation.vert/.frag`) | `6 × partículas` vértices, sin búfer | posiciones de las partículas a partir de un hash de `gl_VertexID / 6`, ajustadas dentro de un cubo de 24 m alrededor de la cámara para que las gotas queden fijas en el mundo. La lluvia es un trazo a lo largo de la velocidad de la gota relativa a la cámara durante 1/30 s; la nieve es un copo redondo que revolotea |

Todas las superficies iluminadas terminan en `finishSurface()` (`lighting.glsl`): perspectiva
aérea, después nubes y niebla entre la cámara y la superficie, y después la multiplicación por
`e_exposure` (la preexposición del SSBO 0), limitada a 60 000 para no salirse de `RGBA16F`
(mayor valor finito: 65 504). `sky.frag`, `stars.frag` y `precipitation.vert` aplican ellos
mismos la misma multiplicación y el mismo límite.

Los tipos de precipitación llegan a la GPU como un código en `WeatherUniforms.precip.x`:
0 ninguna, 1 llovizna, 2 lluvia, 3 nieve, 4 aguanieve. El número de partículas viene de la
meteorología (`particles`); con 0 no se dibuja nada.

## 17. Destinos HDR, resolución, exposición y mapeo de tonos

### Destinos

`HdrTargets` (`renderer.cpp:385`) guarda los destinos fuera de pantalla de una vista. Hay dos
juegos: uno para la vista principal y otro que comparten las vistas insertadas (que se dibujan
una tras otra). Las dos vistas insertadas tienen el mismo tamaño lógico, así que normalmente
el juego se reutiliza; con una relación de píxeles del dispositivo fraccionaria, sus anchuras
redondeadas pueden diferir en un píxel, y entonces el juego se reconstruye entre una y otra.
Los destinos solo se reconstruyen cuando cambia el tamaño o el número de muestras. Tras cada
reconstrucción se comprueba que el framebuffer esté completo.

```mermaid
flowchart LR
    subgraph MSAA["msaaSamples > 0 (por defecto 4)"]
        SC["sceneColor<br/>RGBA16F x N muestras"] --- SF["sceneFbo"]
        SD["sceneDepth<br/>DEPTH32F x N muestras"] --- SF
        SF -- "glBlitNamedFramebuffer<br/>COLOR, NEAREST" --> RF["resolveFbo"]
        RF --- RT["resolved<br/>RGBA16F, NEAREST"]
    end
    subgraph NOMS["msaaSamples = 0"]
        SD2["sceneDepth DEPTH32F"] --- SF2["sceneFbo"]
        SF2 --- RT2["resolved RGBA16F<br/>(se dibuja directamente)"]
    end
    RT --> U4["unidad de textura 4"]
    RT2 --> U4
```

La pestaña Ajustes ofrece 0, 2, 4 u 8 muestras (por defecto 4). `Renderer::setSettings()`
limita el valor a 0–8 y convierte 1 en 0; después `renderView()` lo limita a
`GL_MAX_SAMPLES`. La resolución es un blit `NEAREST` solo del color: la profundidad nunca se
resuelve, porque nada la lee después de la escena.

### Medición y mapeo de tonos

```mermaid
sequenceDiagram
    participant HDR as HDR resuelto (unidad 4)
    participant H as histogram.comp
    participant SS as SSBO 0 ExposureState
    participant T as tonemap.frag
    participant E as exposure.comp
    participant CPU as Viewport

    Note over HDR: colores ya x e_exposure (fotograma n-1)
    HDR->>H: texelFetch, grupos de 16x16
    H->>H: luminancia / e_exposure -> intervalo log2<br/>histograma en memoria compartida, atomicAdd
    H->>SS: atomicAdd e_histogram[256]
    HDR->>T: texelFetch en gl_FragCoord - desplazamiento
    SS->>T: e_exposure (para la mezcla escotópica)
    T->>T: gotas en la lente, balance de blancos,<br/>mezcla mesópica, ACES, sRGB, tramado
    T-->>CPU: escrito en el búfer trasero
    SS->>E: histograma (media del 10 % al 98 %)
    E->>E: EV100 objetivo, adaptación con tau 0.6 s / 2.5 s<br/>(manual, o reinicio a la estimación)
    E->>SS: e_ev100, e_exposure, borra el histograma
    SS-->>CPU: copiado a un búfer mapeado del anfitrión cada 0.5 s<br/>(readExposure, para la barra de estado)
```

Puntos a tener en cuenta:

- **Preexposición.** Los shaders multiplican su salida por `e_exposure` antes de escribir en
  el destino HDR, de modo que tanto las escenas claras como las oscuras usan el rango útil de
  un float de 16 bits. El mapeo de tonos solo la deshace para la mezcla de visión nocturna
  (escotópica).
- **Un fotograma de retraso.** El histograma del fotograma *n* fija la exposición que usa el
  fotograma *n + 1*. Así se evita un viaje de ida y vuelta GPU → CPU; la exposición nunca sale
  de la GPU salvo por la lectura lenta para la barra de estado.
- **Solo la vista principal.** Las vistas insertadas no ejecutan el histograma ni la
  actualización de la exposición; reutilizan la exposición de la vista principal.
- **sRGB.** `GL_FRAMEBUFFER_SRGB` está desactivado: `tonemap.frag` codifica sRGB por sí mismo
  y añade ±0.5/255 de tramado contra las bandas.
- **El mapeo de tonos escribe en un rectángulo.** `glViewport(view.x, glY, w, h)` con
  `glY = target.height − view.y − h`, porque los rectángulos de Qt se cuentan desde arriba y
  los de OpenGL desde abajo. `u_offset` (posición 0) indica al shader dónde empieza su
  rectángulo.

Los números que hay detrás del diagrama (`histogram.comp`, `exposure.comp`, `tonemap.frag`; la
copia en CPU de las fórmulas está en `exposure.cpp`):

| Paso | Detalle |
|---|---|
| Histograma | luminancia absoluta `L = luminance(rgb) / e_exposure`; intervalo 0 = negro (L ≤ 2⁻¹⁶); los intervalos 1–255 cubren linealmente log₂ L de −16 a 18 (≈ 1.5 × 10⁻⁵ a 2.6 × 10⁵ cd/m²) |
| Media | media de log₂ L sobre los píxeles situados entre los puntos del 10 % y del 98 % del histograma |
| EV100 objetivo | `EV = log₂(L_media × 100 / 12.5)`, más un sesgo para escenas oscuras `clamp((8 − EV) × 0.35, 0, 6)` (la noche sigue viéndose más oscura que el día), más la compensación; limitado a −12 … 18 |
| Adaptación | `EV += (objetivo − EV)(1 − e^(−dt/τ))`, τ = 0.6 s cuando el objetivo es menor (la escena se ha oscurecido) y 2.5 s cuando es mayor. El modo manual usa `u_manualEv`; un reinicio salta a `estimateEv100()`, una estimación en CPU a partir del Sol, la Luna y el crepúsculo |
| Preexposición | `e_exposure = 1 / (1.2 × 2^EV100)` (basada en saturación), EV100 inicial = 12 |
| Balance de blancos | matriz constante que hace neutro un cuerpo negro de 6000 K (`kDaylightWhiteK`, `whiteBalanceMatrix()`) |
| Mezcla mesópica | peso fotópico `clamp((log₁₀ L + 2.5) / 3, 0, 1)`: color completo por encima de ≈ 3 cd/m², totalmente escotópica (desaturada y desplazada al azul por (0.85, 0.95, 1.15)) por debajo de ≈ 0.003 cd/m² |
| Curva | ajuste ACES de Narkowicz (2015) y después la función de transferencia sRGB |
| Gotas en la lente | solo cuando `u_lens.x` (humedad) > 0: gotas sobre una rejilla de celdas de un octavo de la altura de la vista |

## 18. Vistas insertadas y la superposición 2D (HUD)

En el modo de persecución se dibujan dos vistas pequeñas (cenital y trasera) en el mismo búfer
trasero después de la vista principal; después la superposición 2D va encima de todo:

```
 ┌───────────────────────────────────────────────────────────────┐
 │ Búfer trasero de la ventana (framebuffer por defecto)         │
 │                                                               │
 │   vista principal: renderFrame(target, frame)                 │
 │                                                               │
 │   renderOverlay(target, overlay): paneles del HUD, brújula,   │
 │   misión, marcadores, marcos de las vistas, atribución        │
 │                                                               │
 │ ┌──────────────┐                             ┌──────────────┐ │
 │ │ vista        │  renderInset(target, rect,  │ vista        │ │
 │ │ cenital (N↑) │  frame con otra cámara)     │ trasera      │ │
 │ └──────────────┘                             └──────────────┘ │
 └───────────────────────────────────────────────────────────────┘
                         │ swapBuffers
                         ▼
                    ventana en pantalla
```

**Vistas insertadas.** `Viewport::renderInsets()` copia el `FrameInput` principal, pone
`dtSeconds = 0` y `resetExposure = false`, y solo cambia la cámara. El renderizador toma la
relación de aspecto de la cámara del rectángulo. Cada vista insertada se puede ocultar en la
pestaña Ajustes ("Show top view", "Show behind view"). Las vistas insertadas reutilizan los
bloques de terreno elegidos para la cámara principal y el juego de destinos HDR de las vistas
insertadas.

Geometría (`Viewport::chaseInsetRects()`): las dos vistas insertadas se apoyan en el borde
inferior, la cenital en la esquina izquierda y la trasera en la derecha, a 12 px × escala del
HUD de los bordes. Una vista insertada es 16:9 y ocupa el 22 % del ancho de la vista, salvo
que así resulte más alta que el 28 % de la altura de la vista. La escala del HUD es
`clamp(altura / 720, 0.8, 2)`. Las vistas insertadas solo aparecen en el modo de persecución,
y solo cuando la vista mide al menos 320 × 240 píxeles lógicos. `renderInset()` recorta el
rectángulo al destino y se salta una vista insertada menor de 2 × 2 píxeles.

**Construcción de la superposición (CPU, sin Qt).** `Viewport::drawOverlay()` vacía su
`graphics::Overlay` y la rellena con funciones de `ds::sim` (`src/core/sim/hud_overlay.cpp`):
`drawHud()` (cámaras del vehículo), `drawCompass()` (cámara libre), `drawMapMarker()` y
`drawInsetFrame()` (vistas insertadas de persecución), `drawAttribution()`. Cada llamada
registra **comandos**, uno por forma o tramo de texto, con sus triángulos:

| Primitiva | Teselado |
|---|---|
| Polígono relleno, rectángulo redondeado, elipse | recorte de orejas (`triangulatePolygon()`), cualquier polígono simple, en cualquier sentido de giro |
| Trazo (línea, polilínea, rectángulo, contorno de elipse) | un cuadrilátero por segmento, uniones rellenas como bisel, inglete o cuña redonda, extremos cuadrados |
| Línea discontinua | un cuadrilátero por trazo (4 anchos de trazo, 2 de hueco, extremos cuadrados) |
| Texto | un cuadrilátero por glifo, del atlas de glifos; un comando de halo y después uno de relleno |

**Glifos.** `GlyphAtlas` (`src/core/graphics/glyph_atlas.cpp`) abre la fuente del HUD con
FreeType: B612 de `assets/fonts`, si no DSEG14 Classic, si no una fuente monoespaciada del
sistema, más fuentes de respaldo del sistema para los caracteres que le falten (✓ ✗, espacios
finos). Cada glifo se rasteriza la primera vez que se usa como **campo de distancia con
signo** (`FT_RENDER_MODE_SDF`, FreeType 2.11 o posterior; `kBasePx` = 48 px por em,
extensión `kSpreadPx` = ±10 px) y se empaqueta por estantes, con 1 téxel vacío entre glifos,
en un único atlas R8 (512² téxeles, se duplica cuando se llena, como máximo 4096²). El
renderizador vuelve a subir el atlas entero (`glTextureSubImage2D`, alineación de
desempaquetado 1) siempre que cambia su `version()`, lo que solo ocurre cuando aparece un
carácter nuevo; solo se crea una textura nueva cuando el atlas crece. Un único atlas sirve
para todos los tamaños de texto: el campo se escala.

**Dibujo (GPU).** `Renderer::renderOverlay()` dibuja en dos pasos:

```mermaid
flowchart TB
    V["Vértices de la superposición, una subida<br/>atlas de glifos, se sube si cambió"] --> D
    D["Destino de la superposición: RGBA8, MSAA 4x, profundidad-stencil<br/>para cada comando:<br/>forma: stencil NOTEQUAL ref, después REPLACE<br/>texto: halo o glifos a partir del campo de distancia"]
    D -- "blit (resolución)" --> RES["RGBA8 resuelto<br/>alfa premultiplicado"]
    RES -- "overlay_composite.frag<br/>mezcla ONE, ONE_MINUS_SRC_ALPHA" --> BB[("Búfer trasero")]
```

1. **En el destino de la superposición.** El color se borra a negro transparente y el stencil
   a 0; mezcla `ONE, ONE_MINUS_SRC_ALPHA` (premultiplicada; `overlay.frag` multiplica el color
   del vértice, con alfa directo, por su alfa). Cada comando de **forma** recibe su propia
   referencia de stencil (1, 2, 3 …) con `glStencilFunc(NOTEQUAL, ref)` y
   `glStencilOp(KEEP, KEEP, REPLACE)`: una muestra solo se dibuja si aún no tiene ese valor, y
   entonces lo toma. Por eso los triángulos de una misma forma que se solapan (las uniones de
   un trazo, el borde interior de un anillo) se mezclan **una sola vez**: una línea translúcida
   no tiene uniones más oscuras, igual que con `QPainter`. Tras 255 formas se borra el stencil
   y las referencias vuelven a empezar en 1. El antialiasing de las formas lo dan las
   4 muestras. Los comandos de **texto** no escriben stencil (`ALWAYS`, máscara 0) y muestrean
   el campo de los glifos: distancia en píxeles del dispositivo
   `d = (campo − 0.5) · escala + desplazamiento`, cobertura `clamp(d + 0.5, 0, 1)`; los
   fragmentos con cobertura 0 se descartan. El comando de halo usa
   `desplazamiento = (contorno + engrosamiento) / 2` y el de glifo
   `desplazamiento = engrosamiento / 2`, lo que reproduce `QPainter` trazando el contorno del
   glifo con una pluma de esa anchura. La escala y el desplazamiento se dan en unidades de
   superposición y se multiplican por la relación de píxeles del dispositivo (`u_distance`,
   posición 3). Los comandos pueden llevar un rectángulo de recorte, aplicado como scissor
   redondeado hacia fuera a píxeles enteros del dispositivo y volteado a las filas de abajo
   arriba de OpenGL: el marcador del mapa se recorta a la vista cenital.
2. **Sobre el fotograma.** El destino multimuestreado se resuelve con un blit `NEAREST` y
   después un triángulo a pantalla completa (`overlay_composite.frag`, `texelFetch` en
   `gl_FragCoord`, unidad de textura 8) lo mezcla sobre el destino con alfa premultiplicado.

El destino de la superposición usa `min(4, GL_MAX_SAMPLES)` muestras, o ninguna si eso es
menos de 2; su adjunto de profundidad-stencil es `GL_DEPTH24_STENCIL8` (solo se usa el
stencil). Sigue el tamaño del destino y solo se reconstruye cuando este cambia.
`renderOverlay()` vuelve en el acto cuando la superposición no tiene ningún comando.

Los colores son valores sRGB de 8 bits que se mezclan tal como están guardados (sin
`FRAMEBUFFER_SRGB`), como hacía `QPainter`, de modo que el HUD se ve igual. La línea clara del
marco de las vistas insertadas se ajusta a píxeles enteros del dispositivo.

Tras la superposición el renderizador deja un estado neutro: programa 0, VAO 0, mezcla y
pruebas de stencil y scissor desactivadas, máscara de stencil 0xFF. Después el viewport
intercambia los búferes, libera el contexto (`doneCurrent()`) y programa el siguiente
fotograma.

## 19. Estado de la GPU en cada pasada

| Pasada | Framebuffer | Viewport | Prueba / función / escritura de profundidad | Descarte de caras | Mezcla | Otros |
|---|---|---|---|---|---|---|
| LUT, irradiancia del cielo | — | — | — | — | — | cómputo |
| Cascada de sombras *i* | FBO de sombras *i* | tamaño de sombra² | sí / `LESS` / sí, borrado a 1 | no | no | `DEPTH_CLAMP`, desplazamiento de polígonos 1.5, 2; `ZERO_TO_ONE` |
| Terreno, objetos opacos | escena HDR | tamaño de la vista | sí / `GREATER` / sí, borrado a 0 | traseras, CCW | no | `ZERO_TO_ONE`; `MULTISAMPLE` si hay muestras > 0; color borrado a (0, 0, 0, 1) |
| Agua | escena HDR | tamaño de la vista | sí / `GREATER` / sí | **no** | no | VAO vacío |
| Cielo | escena HDR | tamaño de la vista | sí / `GEQUAL` / **no** | no | no | triángulo a pantalla completa |
| Estrellas | escena HDR | tamaño de la vista | sí / `GEQUAL` / no | no | `ONE, ONE` | `PROGRAM_POINT_SIZE` |
| Objetos translúcidos | escena HDR | tamaño de la vista | sí / `GREATER` / no | no | `SRC_ALPHA, ONE_MINUS_SRC_ALPHA` | |
| Precipitación | escena HDR | tamaño de la vista | sí / `GREATER` / no | no | `SRC_ALPHA, ONE_MINUS_SRC_ALPHA` | VAO vacío |
| Resolución | escena → resolución | — | — | — | — | blit |
| Histograma | — | — | — | — | — | cómputo |
| Mapeo de tonos | búfer trasero | rectángulo de la vista | **no** | no | no | `FRAMEBUFFER_SRGB` desactivado; `NEGATIVE_ONE_TO_ONE` |
| Exposición | — | — | — | — | — | cómputo |
| Formas y texto de la superposición | FBO de superposición (MSAA 4×) | tamaño de la ventana | no | no | `ONE, ONE_MINUS_SRC_ALPHA` | stencil una vez por forma; scissor por comando; máscara de color toda activa |
| Resolución de la superposición | superposición → resuelta | — | — | — | — | blit |
| Composición de la superposición | búfer trasero | tamaño de la ventana | no | no | `ONE, ONE_MINUS_SRC_ALPHA` | triángulo a pantalla completa; stencil desactivado; `FRAMEBUFFER_SRGB` desactivado |

El estado se cambia de forma incremental: cada paso cambia solo lo que difiere del paso
anterior, así que las pasadas dependen de su orden. El cielo y las estrellas heredan la prueba
de profundidad de la pasada opaca, el mapeo de tonos cuenta con que la pasada de escena haya
desactivado al terminar la prueba de profundidad, la mezcla y el descarte de caras, y la
composición de la superposición conserva la función de mezcla de la pasada de superposición.
Por tanto, reordenar las pasadas obliga a revisar esta tabla. Los bloques uniform, los búferes
de almacenamiento y las unidades de textura siguen enlazados durante toda la vista
(sección 10). Solo `renderOverlay()` restaura un estado neutro al terminar (sección 18).
`GL_MULTISAMPLE`, activado por defecto en OpenGL, no se desactiva nunca.

## 20. Sincronización y barreras de memoria

OpenGL ordena por sí mismo las llamadas de dibujo, pero las escrituras que hacen los compute
shaders a través de imágenes o búferes de almacenamiento necesitan un `glMemoryBarrier`
explícito antes de que otra cosa las lea.

| Después de | Barrera | Para que |
|---|---|---|
| `transmittance.comp`, `multiscatter.comp` (escrituras de imagen) | `TEXTURE_FETCH` \| `SHADER_IMAGE_ACCESS` | la LUT siguiente y las pasadas posteriores muestreen datos completos |
| `skyview.comp` | `TEXTURE_FETCH` | `sky_irradiance`, el cielo y las superficies lean la LUT |
| `sky_irradiance.comp` (escritura en SSBO) | `SHADER_STORAGE` | los fragment shaders lean `e_skyIrradiance` |
| blit de resolución MSAA | `TEXTURE_FETCH` \| `FRAMEBUFFER` | el histograma y el mapeo de tonos lean la imagen resuelta |
| `histogram.comp` | `SHADER_STORAGE` | `exposure.comp` lea los intervalos completos |
| antes y después de `exposure.comp` | `SHADER_STORAGE` | los shaders del fotograma siguiente lean el nuevo `e_exposure` |
| blit de resolución de la superposición | `TEXTURE_FETCH` \| `FRAMEBUFFER` | la composición lea la superposición resuelta |

La CPU nunca espera a la GPU durante un fotograma normal. Las únicas llamadas que sincronizan
son `readPixels()`, que solo usan las pruebas y `Viewport::grabFramebuffer()`, y
`readExposure()`, que se hace cada 0.5 s (`Viewport::exposureClock_`, al menos 500 ms) para
mostrar el EV100 en la interfaz. `readExposure()` (`renderer.cpp:876`):

1. `glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT)`, para que la copia vea las escrituras de
   los compute shaders;
2. `glCopyNamedBufferSubData` de la cabecera de 48 bytes del SSBO 0 a `exposureReadback`, un
   búfer en memoria del anfitrión (`GL_CLIENT_STORAGE_BIT`, mapeado de forma persistente y
   coherente una sola vez en `loadResources()`);
3. `glFenceSync` y después `glClientWaitSync` con `GL_SYNC_FLUSH_COMMANDS_BIT` y un tiempo
   máximo de 1 s; si se agota o falla, la lectura de esa vez queda vacía (EV100 0);
4. `memcpy` desde el mapeo.

Leer el SSBO directamente con `glGetNamedBufferSubData` haría que el controlador de NVIDIA lo
sacara de la memoria de vídeo (un "Buffer performance warning" en el registro de depuración).
Esa lectura directa solo queda como alternativa, si el mapeo falló.

`readPixels()` lee `GL_BACK` del framebuffer por defecto (o `COLOR_ATTACHMENT0` de un FBO) como
RGBA8 con alineación de empaquetado 1, invierte las filas para que empiecen por arriba y pone
el alfa a 255.

Los intercambios de búferes van al ritmo del V-Sync: tras `swapBuffers()` el viewport encola el
siguiente paso de simulación y `requestUpdate()`; el siguiente fotograma se dibuja en el evento
`UpdateRequest` (FRAME_PIPELINE §4).

## 21. Cachés, liberación y memoria de GPU

| Recurso | Tamaño | A 1920 × 1080, valores por defecto | Vida |
|---|---|---|---|
| Destinos HDR (principal) | w × h × ((8 B color + 4 B profundidad) × muestras + 8 B resuelto); sin MSAA w × h × 12 B | 116 MB (4×) | hasta que cambia el tamaño o el MSAA |
| Destinos HDR (vistas insertadas) | lo mismo, al tamaño de la vista insertada | 5.6 MB para una vista de 422 × 238 | ídem |
| Mapa de sombras | 3 × tamaño² × 4 B | 50 MB (48 MiB) a 2048² | hasta que cambia el tamaño |
| LUT de la atmósfera | 610 304 B | 0.6 MB | toda la sesión |
| Albedo lunar | `R16F`, cadena completa de mipmaps | pequeño | toda la sesión |
| Búferes de los bloques de terreno | 16 B × (n² + 4n) por bloque | 275 kB por bloque (n = 129) | 240 fotogramas tras su último uso |
| Búfer de índices compartido de los bloques | 2 B × (6 (n − 1)² + 24 (n − 1)) | 203 kB | hasta que cambia el tamaño de la rejilla |
| Búferes de las mallas | 44 B × vértices + 4 B × índices | — | 240 fotogramas tras su último uso |
| Array de ortofotos | 349 524 B × capas (teselas de 256 px) | hasta 1 GiB, o ≈ 716 MB con un límite del controlador de 2048 capas | crece duplicándose; se reutilizan las teselas usadas hace más tiempo |
| SSBO de estrellas | 32 B × estrellas | — | se sustituye cuando cambia la lista de estrellas (una vez por día simulado) |
| SSBO de exposición + lectura | 1072 B + 48 B | — | toda la sesión |
| Destino de la superposición | w × h × ((4 B color + 4 B profundidad-stencil) × muestras + 4 B resuelto) | 75 MB (4×) | hasta que cambia el tamaño de la ventana |
| Búfer de vértices de la superposición | 20 B × vértices, al menos 64 KiB, se duplica cuando hace falta | — | toda la sesión |
| Atlas de glifos | `R8`, 512² B (256 KiB), se duplica cuando se llena, como máximo 4096² (16 MiB) | 256 KiB | toda la sesión; se vuelve a subir cuando se añade un glifo |

Un presupuesto de memoria menor que las teselas visibles hace que el fotograma use teselas más
bastas en todos los bloques (`levelBias`), en lugar de dejar huecos.

## 22. Depuración, estadísticas y pruebas

- **Salida de depuración.** Arranque con `--gl-debug` (o use una compilación Debug). El
  contexto se crea con el indicador de depuración y `Renderer::initialize()` instala una
  función de retorno `GL_KHR_debug` con salida síncrona. Los mensajes del controlador van al
  registro de la aplicación con un nivel que sigue a su gravedad: alta → error, media → warn,
  baja → debug, notificación → trace.
- **Errores de shader.** Se informan con el fichero fuente y la línea, también dentro de los
  ficheros de inclusión (sección 7). En el arranque aparecen en un diálogo; durante la recarga
  en caliente, en el registro.
- **Comprobación de framebuffers.** Los framebuffers HDR, de superposición y de sombras se
  comprueban con `glCheckNamedFramebufferStatus` cada vez que se (re)construyen; uno
  incompleto se registra como error y el fotograma continúa.
- **Nombres de objetos.** `loadResources()` registra con nivel `info` los nombres de los UBO de
  sombras, luces y meteorología y de las tres texturas de las LUT, para encontrarlos en una
  captura de RenderDoc o apitrace.
- **Estadísticas del fotograma.** `Renderer::lastStats()` devuelve un `FrameStats`: llamadas de
  dibujo y de despacho (los despachos de cómputo cuentan como llamadas de dibujo), bloques
  dibujados y descartados, objetos, cascadas de sombras, focos, partículas de precipitación,
  triángulos, bloques residentes, teselas de ortofoto, bytes y subidas, comandos de
  superposición. `renderFrame()` reinicia los contadores, así que abarcan la vista principal,
  las vistas insertadas y la superposición de un fotograma. La barra de estado muestra a partir
  de ellos la tasa de fotogramas (medida durante al menos 250 ms) y el número de bloques
  (`MainWindow`, `statsUpdated`).
- **Pruebas.**
  - `tests/unit/renderer_test.cpp`: el renderizador sin contexto: requiere 4.5, empieza sin
    inicializar, un cargador nulo o uno que no resuelve ninguna función es un error,
    `renderFrame()` sin contexto no hace nada, el color de borrado se puede cambiar.
  - `tests/unit/overlay_test.cpp`: sin contexto: UTF-8, triangulación, comandos de formas,
    rectángulos de recorte, atlas de glifos (métricas, empaquetado, fuentes de respaldo),
    alineación y recorte con puntos suspensivos del texto, fuentes y disposición del HUD,
    proyección a la pantalla.
  - `tests/integration/opengl_test.cpp`: sobre un contexto 4.5 core real (se omite si no lo
    hay), la comprobación inicial coincide con el renderizador, el renderizador se inicializa
    y borra un destino, y el viewport de la ventana principal queda listo, dibuja el dron, el
    HUD, los marcos de las vistas insertadas, los elementos de la misión y las figuras de los
    obstáculos (leídos con `Viewport::grabFramebuffer()`), recibe las teclas mientras los
    atajos de la ventana principal siguen funcionando, no envía señales de simulación mientras
    se pinta la vista 3D y sobrevive a `recreateContext()`.
  - `tests/integration/hud_overlay_test.cpp`: el HUD dibujado por `renderOverlay()` en un
    framebuffer fuera de pantalla (línea de meteorología, placa del panel de posición,
    indicadores del vehículo terrestre), y un trazo translúcido que se cruza consigo mismo y se
    mezcla una sola vez.
  - `tests/integration/scene_render_test.cpp`: todos los shaders compilan, y los errores de
    shader indican el fichero y la línea. Las escenas tienen las propiedades de imagen
    esperadas: mediodía, puesta de sol, luna llena (con el disco iluminado hacia el Sol), noche
    sin luna con estrellas, la sombra del dron a mediodía, una vista insertada dibujada en su
    rectángulo con la exposición principal, un faro de noche, cielo cubierto (cielo gris,
    suelo más oscuro, sin sombra del dron, sin estrellas de noche), nubes dispersas, niebla,
    lluvia y nieve, suelo mojado y nevado, ortofotos dentro del presupuesto de GPU, gotas en la
    lente, relámpagos, exposición manual. `FrameTimeAt1080p` imprime el tiempo de fotograma con
    y sin meteorología intensa y, con controladores de hardware (no llvmpipe ni softpipe), exige
    menos de 16.7 ms; no se ejecuta en GitHub Actions. Se usan comprobaciones de propiedades en lugar de imágenes de referencia,
    que difieren entre controladores.
- **Herramientas externas.** RenderDoc o `apitrace` pueden capturar un fotograma; cada pasada
  es un grupo de dibujos separado y reconocible, en el orden de la sección 12.

## 23. Mapa del código fuente

| Tema | Fichero |
|---|---|
| Formato de superficie, comprobación inicial | `src/app/main.cpp`, `src/app/opengl_check.cpp` |
| Ventana del viewport, ciclo de vida del contexto, programación de fotogramas, vistas insertadas, superposición | `src/app/viewport.cpp`, `src/app/include/ds/app/viewport.hpp` |
| Incrustación de la ventana del viewport | `MainWindow::createViewport()`, `src/app/main_window.cpp` |
| Disposición del HUD (sin Qt) | `src/core/sim/hud_overlay.cpp` |
| Superposición 2D: formas, texto, triangulación | `src/core/graphics/overlay.cpp` |
| Atlas de glifos (FreeType SDF) | `src/core/graphics/glyph_atlas.cpp` |
| Pasada de superposición, lectura de píxeles | `Renderer::renderOverlay()`, `Renderer::readPixels()` en `src/core/graphics/renderer.cpp` |
| Interfaz del renderizador, `FrameInput`, ajustes, estadísticas | `src/core/graphics/include/ds/graphics/renderer.hpp` |
| Implementación del renderizador, reflejos de los UBO, lista de programas (`ProgramId`), pasadas | `src/core/graphics/renderer.cpp` |
| Límite de focos (`kMaxSpotLights`) | `src/core/graphics/include/ds/graphics/light.hpp` |
| `StarInstance` (elemento del SSBO de estrellas) | `src/core/graphics/include/ds/graphics/sky_model.hpp` |
| Cortes de las cascadas (`kDefaultShadowSplitsM`) | `src/core/graphics/include/ds/graphics/shadow_cascades.hpp` |
| Punto blanco de la luz diurna, EV100 ↔ exposición | `src/core/graphics/include/ds/graphics/exposure.hpp` |
| Manejadores GL RAII | `src/core/graphics/gl_objects.hpp` |
| Programas, recarga en caliente | `src/core/graphics/shader_library.hpp`, `.cpp` |
| Expansión de `#include`, traducción de los registros de error | `src/core/graphics/shader_source.cpp` |
| Array de texturas de ortofoto | `src/core/graphics/ortho_textures.hpp`, `.cpp` |
| Cascadas de sombras | `src/core/graphics/shadow_cascades.cpp` |
| Cámara, proyección con Z invertida, frustum | `src/core/graphics/camera.cpp` |
| Fórmulas de exposición (copia en CPU), balance de blancos | `src/core/graphics/exposure.cpp` |
| Estado del cielo, estrellas | `src/core/graphics/sky_model.cpp` |
| Meteorología en forma para la GPU | `src/core/graphics/weather_view.cpp` |
| Formatos de malla, carga (glTF, OBJ) | `src/core/graphics/mesh.cpp`, `mesh_loader.cpp` |
| Vértice y bloque de terreno | `src/core/terrain/include/ds/terrain/chunk.hpp` |
| GLSL | `assets/shaders/` |
| Cargador glad | `third_party/glad` |

## Anexo A. Acrónimos y abreviaturas

Se da el desarrollo original (en inglés) y su significado.

| Término | Significado | Dónde |
|---|---|---|
| ACES | Academy Color Encoding System; aquí, su curva de tonos fílmica, en el ajuste de Narkowicz (2015) | §17 |
| AMD | Advanced Micro Devices, fabricante de GPU | §7 |
| AMSL | Above Mean Sea Level: sobre el nivel medio del mar | §10 |
| CCW | Counter-clockwise: sentido antihorario (giro de las caras delanteras) | §19 |
| CPU | Central Processing Unit: unidad central de procesamiento | todo el documento |
| DSA | Direct State Access: funciones de OpenGL 4.5 (`glCreate*`, `glNamed*`, `glTexture*`) que modifican un objeto sin enlazarlo | §1, §6 |
| EGL | Interfaz de Khronos entre OpenGL y el sistema de ventanas nativo (Wayland, sistemas embebidos) | §4 |
| EGSR | Eurographics Symposium on Rendering | §13 |
| EV, EV100 | Exposure Value: valor de exposición; EV100 es el valor de exposición a ISO 100 | §17 |
| FBO | Framebuffer Object: objeto framebuffer | §6, §17, §18 |
| GL | OpenGL (Open Graphics Library) | todo el documento |
| glad | Generador de cargadores de funciones de OpenGL (un nombre, no un acrónimo) | §4 |
| GLSL | OpenGL Shading Language: lenguaje de shaders de OpenGL | §7 |
| glTF | GL Transmission Format (formato de modelos 3D de Khronos) | §23 |
| GLX | OpenGL Extension to the X Window System: extensión de OpenGL para X11 | §4 |
| GPU | Graphics Processing Unit: unidad de procesamiento gráfico | todo el documento |
| GUI | Graphical User Interface: interfaz gráfica de usuario; el hilo GUI es el hilo principal de Qt | §2, §5 |
| HDR | High Dynamic Range: alto rango dinámico | §1, §17 |
| HUD | Head-Up Display: los instrumentos dibujados sobre la vista 3D | §18 |
| KHR | Khronos: prefijo de las extensiones ratificadas por el Khronos Group (`GL_KHR_debug`) | §4, §22 |
| LRU | Least Recently Used: usado hace más tiempo (orden de liberación) | §15, §21 |
| LUT | Look-Up Table: tabla de consulta, aquí una textura de valores precalculados | §13 |
| MSAA | Multisample Anti-Aliasing: antialiasing por multimuestreo | §17, §18 |
| NDC | Normalised Device Coordinates: coordenadas normalizadas del dispositivo (−1 … 1), como en `v_ndc` | §7 |
| OBJ | Formato de modelos 3D Wavefront OBJ | §23 |
| PCF | Percentage-Closer Filtering: filtrado por porcentaje más cercano (bordes de sombra suaves) | §14 |
| PDF | Portable Document Format | cabecera |
| PGM | Portable GrayMap: imagen en escala de grises (`moon_albedo.pgm`) | §3 |
| RAII | Resource Acquisition Is Initialization: un objeto posee un recurso y lo libera en su destructor | §6 |
| Rec. 709 | Recomendación UIT-R BT.709: primarios de la televisión HD, cuyos pesos de luminancia usa `luminance()` | §7 |
| SDF | Signed Distance Field: campo de distancia con signo | §18 |
| sRGB | Espacio de color RGB estándar (IEC 61966-2-1) y su curva de transferencia | §17, §18 |
| SSBO | Shader Storage Buffer Object: búfer de almacenamiento para shaders | §10 |
| std140, std430 | Disposiciones de memoria estándar de los bloques uniform y de almacenamiento de GLSL | §10 |
| UBO | Uniform Buffer Object: búfer de uniforms | §10 |
| UTF-8 | Unicode Transformation Format, 8 bits | §22 |
| VAO | Vertex Array Object: objeto de array de vértices | §11 |
| V-Sync | Vertical synchronization: sincronización vertical; los intercambios de búferes esperan al refresco de la pantalla | §5, §20 |

**Nombres de formatos.** Los formatos internos de OpenGL indican sus canales, después los bits
por canal y después el tipo: sin sufijo significa entero sin signo normalizado (0 … 1), y `F`
significa coma flotante. Así, `R8` es un canal de 8 bits, `R16F` un float de 16 bits, `RGBA8`
cuatro canales de 8 bits, `RGBA16F` y `RGBA32F` cuatro floats de 16 o 32 bits, `SRGB8_ALPHA8`
color codificado en sRGB con alfa lineal, `DEPTH_COMPONENT32F` profundidad float de 32 bits, y
`DEPTH24_STENCIL8` profundidad de 24 bits con un stencil de 8 bits. En las disposiciones de
vértices, `snorm16` es un entero de 16 bits con signo leído como −1 … 1 y `unorm8` un entero de
8 bits sin signo leído como 0 … 1.
