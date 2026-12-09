/* gpu_vk.h: the raw Vulkan device of the GPU PPU (designs/vulkan-ppu.md, "Backend module"). Host only.
 *
 * One instance, one physical device, one queue family with compute (and present, once a window surface is given), a command pool,
 * host-visible buffers, compute pipelines from SPIR-V and timestamp queries. The offscreen path (no window) enables no extension. The
 * window path (later: the live-window step) passes the surface instance extensions SDL_Vulkan_GetInstanceExtensions names and asks for
 * present support; the device then enables VK_KHR_swapchain and, where offered, the latency extensions recorded in GpuVkCaps.
 *
 * Extensions: core Vulkan and KHR/EXT extensions only, each optional with a fallback (user decision 2026-12-09: no vendor-prefixed
 * extension, VK_AMD_*, VK_NV_*, VK_INTEL_*, VK_GOOGLE_*, VK_MVK_*, ...). gpu_vk_extension_allowed is the one rule; gpu_vk_open refuses
 * (returns 0) when any instance or device extension it would enable breaks it, so none can creep in later.
 *
 * Device choice: SNESRECOMP_GPU_DEVICE=auto|gpu|cpu|<index> (vkEnumeratePhysicalDevices order) overrides the caller's preference.
 * auto/gpu: discrete > integrated > virtual > CPU; cpu: the CPU device (lavapipe) first, then the auto order. */
#ifndef GPU_VK_H
#define GPU_VK_H
#include <stddef.h>
#include <stdint.h>
#include <vulkan/vulkan.h>

/* What the device offers for presentation and latency (recorded at open; enabled only when a window is asked for) */
typedef struct GpuVkCaps {
  uint8_t swapchain, present_id, present_id2, present_wait, present_wait2, swapchain_maintenance1, present_timing;
  uint8_t timestamps;            /* the queue family has timestamp bits */
} GpuVkCaps;

typedef struct GpuVk {
  VkInstance instance;
  VkPhysicalDevice phys;
  VkDevice device;
  VkQueue queue;
  uint32_t queue_family;
  VkCommandPool pool;
  VkPhysicalDeviceProperties props;
  VkPhysicalDeviceMemoryProperties mem;
  float timestamp_period;        /* ns per tick */
  GpuVkCaps caps;
} GpuVk;

enum { GPU_VK_PREFER_AUTO = 0, GPU_VK_PREFER_GPU = 1, GPU_VK_PREFER_CPU = 2 };

typedef struct GpuVkOpts {
  int prefer;                                  /* GPU_VK_PREFER_* (SNESRECOMP_GPU_DEVICE overrides) */
  const char *const *instance_extensions;      /* window path: the surface extensions; NULL offscreen */
  uint32_t instance_extension_count;
  VkSurfaceKHR (*make_surface)(VkInstance, void *ctx);   /* window path: the queue family must present to it; NULL offscreen */
  void *surface_ctx;
} GpuVkOpts;

/* 1 when `name` may be enabled: "VK_KHR_..." or "VK_EXT_..." */
int gpu_vk_extension_allowed(const char *name);
/* Returns 1, or 0 with a reason in `why` (no loader, no device, no compute queue). */
int gpu_vk_open(GpuVk *vk, const GpuVkOpts *o, char *why, size_t why_len);
void gpu_vk_close(GpuVk *vk);

typedef struct GpuVkBuffer { VkBuffer buffer; VkDeviceMemory memory; void *map; VkDeviceSize size; } GpuVkBuffer;
/* A host-visible, coherent, persistently mapped storage buffer. `readback`: prefer host-cached memory. Returns 1 or 0. */
int gpu_vk_buffer(GpuVk *vk, GpuVkBuffer *b, VkDeviceSize size, int readback);
void gpu_vk_buffer_free(GpuVk *vk, GpuVkBuffer *b);
/* A compute pipeline over `nbuffers` storage buffers at bindings 0..n-1 and `push_bytes` of push constants. Returns 1 or 0. */
typedef struct GpuVkCompute {
  VkShaderModule module; VkDescriptorSetLayout set_layout; VkPipelineLayout layout; VkPipeline pipeline;
  VkDescriptorPool dpool; VkDescriptorSet set;
} GpuVkCompute;
int gpu_vk_compute(GpuVk *vk, GpuVkCompute *c, const uint32_t *spirv, size_t spirv_bytes, unsigned nbuffers, const GpuVkBuffer *buffers,
                   uint32_t push_bytes);
void gpu_vk_compute_free(GpuVk *vk, GpuVkCompute *c);
#endif
