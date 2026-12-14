# CS 1.6 Server-Side Ragdolls (ReHLDS + ReGameDLL_CS + Metamod)

Server-side physics ragdolls for unmodified vanilla Steam Counter-Strike 1.6 clients — zero client DLL injection required.

## Features
- **On-the-fly MDL v10 Slicer (`MdlSlicer`):** Automatically slices standard and custom humanoid player models at end of precache into 11 anatomical submodels inside a single `$bodygroup` (`models/ragdolls/<skin>_v2_<crc32>.mdl`), with watertight midpoint clipping, 2-stage spherical ball-joint domes, and kinematic socket pinning.
- **Dual Switchable Physics Backends (`sv_ragdoll_mode`):**
  - `0` — Off (vanilla CS 1.6 death animations)
  - `1` — **Bullet Physics 3.25** (passive rigid-body ragdolls)
  - `2` — **Open-Delirium++ Hybrid Euphoria** (GTA IV / NaturalMotion-style active ragdolls, zero `GTAIV.exe` or copyrighted game files required)
- **BSP30 World & Static Brush Collision:** Extracts map worldspawn + static `func_wall` / `func_breakable` collision triangles directly from the map `.bsp`.
- **Hitbox & Weapon Ballistics:** Distinct knockback and limb reactions for Head (instant collapse), Chest, Stomach, Arms, Legs, Shotguns (multi-pellet accumulation), AWP/Deagle/Rifles/Pistols, HE Grenades, and C4 blasts.
- **Pre-Death Ground Agony:** Non-headshot kills transition through standing stagger/wound-clutching into active ground writhing (`bodyFoetal`, `bodyWrithe` with `rollOverFlag`, `pedalLegs`) before gradually fading to limp rest.
- **Interactive Corpses:** Shooting lying ragdolls applies localized physical impulses and blood spray.
- **Legacy Linux (`glibc 2.17`) Compatible:** CI builds 32-bit `cs16_ragdolls_mm_i386.so` and `libdelirium_physics.so` inside [`hun1er/oracle-7-cxx-build-env-gnu`](https://github.com/hun1er/cxx-build-env) with `-static-libstdc++ -static-libgcc` for compatibility with MyArena and older Linux hostings.

## Installation (ReHLDS + ReGameDLL_CS + Metamod)
1. Download the build artifact from **GitHub Actions** (`cs16-ragdolls-linux-i386-glibc2.17` or `cs16-ragdolls-windows-x86`).
2. Copy the files to your server:
   - **Linux:** `cstrike/addons/ragdolls/cs16_ragdolls_mm_i386.so` and `cstrike/addons/ragdolls/libdelirium_physics.so`
   - **Windows:** `cstrike/addons/ragdolls/cs16_ragdolls_mm.dll` and `cstrike/addons/ragdolls/delirium_physics.dll`
3. Add the plugin to `cstrike/addons/metamod/plugins.ini`:
   ```ini
   linux addons/ragdolls/cs16_ragdolls_mm_i386.so
   win32 addons/ragdolls/cs16_ragdolls_mm.dll
   ```
4. Ensure `cstrike/models/ragdolls/` is writable by the server (and synced to your FastDL if used).

## Server CVARs & Commands
| CVAR / Command | Default | Description |
|---|---|---|
| `sv_ragdoll_mode` | `2` | `0` = Off, `1` = Bullet 3.25, `2` = Open-Delirium++ Euphoria |
| `sv_ragdoll_max` | `8` | Maximum simultaneous active ragdolls (`1..20`) |
| `sv_ragdoll_lifetime` | `30` | Corpse lifetime in seconds before smooth fadeout |
| `sv_ragdoll_impulse` | `1.0` | Global impulse multiplier |
| `sv_ragdoll_euphoria_ms` | `2000` | Active Euphoria stagger + ground agony duration scale (`0` = instant passive) |
| `sv_ragdoll_sever` | `0` | Enable limb severing on high-damage explosions (`0`/`1`) |
| `sv_ragdoll_debug` | `0` | `1` = 3D physics beams, `2` = beams + console telemetry, `3` = + submodel links |
| `sv_ragdoll_delirium_dll` | `""` | Optional explicit path to `libdelirium_physics.so` / `delirium_physics.dll` |
| `ragdoll_status` | cmd | Prints active backend, precached skins, and ragdoll pool status |
| `ragdoll_debug` | cmd | Prints detailed telemetry for every active ragdoll |

## Local Linux Build (`glibc 2.17`) via Docker
```bash
docker run --rm -v "$PWD:/work" -w /work hun1er/oracle-7-cxx-build-env-gnu:latest bash -euo pipefail -c '
  cmake -S . -B build-linux -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_TOOLCHAIN_FILE=/work/cmake/32bit-toolchain.cmake \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON
  cmake --build build-linux --parallel
'
```
