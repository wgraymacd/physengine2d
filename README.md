# Physics Engine

## Plan

### Roadmap

- start with 2D, then move to 3D
- start with CPU simulation, then CAN move to GPU (or add option)
- start Windows/Mac/Linux first then move to iOS/Android
- 

### Architecture Choices

- using SDL3 for platform layer and GPU
- historically (SDL2), had to use modern graphics API to talk to GPU, but SDL3 has it's own that translates to others depending on platform (D3D12 or Vulkan for Windows, Vulkan for Linux, Metal for macOS)
- if lowest-common-denominator ceiling limit is hit, can write a Vulkan backend directly with SDL still handling the window, for which rendering will be isolated behind and interface for this project

#### Cross-Platform Considerations

- lowest-common-denominator features: abstraction layers expose only what all backends support, so cutting-edge features (ray-tracing, mesh shaders, some bindless techniques), may lag or be unuvailable)
- small performance task
- platform specific bugs still exist
- mobile/web/desktop platforms all have different constrains (memory, CPU power, etc.)
- building and tooling can be a massive pain in the ass
- floating-point determinism can be lost with different types of CPUs, compilers, GPUs (really bad for deterministic/reproducible simulations)

#### Graphics Library Breakdown:

##### SDL3

- industry standard
- Simple DirectMedia Layer
- low-level C lib used by Valve and countless commmercial engines
- battle-tested across platforms
- handles platform layer (creating window, keyboard/mouse/gamepad inputs, events, timing, file access, audio, etc.)
- handles GPU layer (but new, so limited features and NOT battle-tested)

##### SFML

- clean and simple
- higher-level C++ object-oriented lib
- fast and easy
- 2D only

##### raylib

- rapid prototyping powerhouse
- no state objects or boilerplate at all
- super easy

##### GLFW with OpenGL/sokol/bgfx/...:

- graphics programmer's route
- GLFW is tiny, only creates window, sets up context, and reads inputs
- pair GLFW with one of those in title and write custom line/mesh renderer
- zero bloat, maxc performace, full control
- high initial setup time


#### OpenGL vs Vulkan/Metal/DX12 vs wgpu

- opengl deprecated on Mac, not where industry is heading
- Vulkan/Metal/DX12 gives max control and performance but is verbose and difficult and platform-sprecific
- wgpu is an abstraction to all of the above, get one codebase at the cose of a small performance and feature ceiling compared to writing directly against native APIs, main selling point is for web target


## 2D

- This is a cross-platform physics library built in C++.
- more info here

## External Dependencies Used 

- info here (sdl3 or sfml or raylib or or glfw with graphics api like opengl/sokol/bgfx or what)

## Project File Dependency Layout

```cpp
          Types.hpp
              │
           Vec2.hpp
          ┌───┴──────────────┐
   DebugDraw.hpp        Camera2D.hpp
    ┌─────┴──────┐           │
World.hpp   SdlDebugDraw.hpp ┘
    │            │
World.cpp   SdlDebugDraw.cpp <── SDL3
```

things that go in core: Vec2, Vec3, Mat3, quaternions, shared math of any kind, spatial grids and BVHs
things that go in physics2d: rigid bodies for 2d
a new GPU particle renderer would go in render or render_gpu or something like that, implementing same abstractions so that the physics bever changes



# Some Inspo for Physis Goals

- teardown game has awesome physics
- 
