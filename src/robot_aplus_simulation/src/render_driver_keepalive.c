// WSL D3D12 lifetime workaround: retain code used during render-thread teardown.
// Enabled only in the explicitly selected simulator process, before control state.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static void *module_handle;

__attribute__((constructor)) static void KeepRenderDriverMapped(void)
{
  const char *enabled = getenv("ROBOT_APLUS_D3D12_KEEPALIVE");
  if (enabled == NULL || strcmp(enabled, "1") != 0)
    return;

  const char *path = "/usr/lib/wsl/lib/libd3d12core.so";
  // Keep symbols local so D3D12GetInterface resolution through the facade does
  // not change. NODELETE prevents the observed execution of unmapped driver code.
  module_handle = dlopen(path, RTLD_NOW | RTLD_LOCAL | RTLD_NODELETE);
  if (module_handle == NULL)
  {
    fprintf(stderr, "render_driver_keepalive initialization failed pid=%ld: %s\n",
            (long)getpid(), dlerror());
    _exit(94);
  }
  fprintf(stderr, "render_driver_keepalive pid=%ld module=%s scope=LOCAL lifetime=NODELETE\n",
          (long)getpid(), path);
  // Retain the loader reference until process teardown. Gazebo still destroys
  // its sensors, scene, rendering contexts and rendering thread normally.
}
