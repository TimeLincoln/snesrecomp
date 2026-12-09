/* gpu_vk.c: see gpu_vk.h. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gpu_vk.h"

static void say(char *why, size_t n, const char *fmt, const char *a, int b) { if (why && n) snprintf(why, n, fmt, a, b); }

static int has_ext(const VkExtensionProperties *e, uint32_t n, const char *name) {
  for (uint32_t i = 0; i < n; i++) if (!strcmp(e[i].extensionName, name)) return 1;
  return 0;
}

static int type_rank(VkPhysicalDeviceType t, int prefer) {
  int r = t == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 4 : t == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 3 : t == VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU ? 2
        : t == VK_PHYSICAL_DEVICE_TYPE_CPU ? 1 : 0;
  if (prefer == GPU_VK_PREFER_CPU && t == VK_PHYSICAL_DEVICE_TYPE_CPU) r = 9;
  return r;
}

/* the first queue family with compute (and present to `surface` when given) */
static int pick_family(VkPhysicalDevice pd, VkSurfaceKHR surface, uint32_t *out, int *timestamps) {
  uint32_t n = 0; vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, NULL);
  VkQueueFamilyProperties *q = calloc(n ? n : 1, sizeof *q);
  if (!q) return 0;
  vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, q);
  int found = 0;
  for (uint32_t i = 0; i < n && !found; i++) {
    if (!(q[i].queueFlags & VK_QUEUE_COMPUTE_BIT)) continue;
    if (surface) { VkBool32 ok = VK_FALSE; if (vkGetPhysicalDeviceSurfaceSupportKHR(pd, i, surface, &ok) != VK_SUCCESS || !ok) continue; }
    *out = i; *timestamps = q[i].timestampValidBits != 0; found = 1;
  }
  free(q);
  return found;
}

int gpu_vk_extension_allowed(const char *name) {
  return name && (!strncmp(name, "VK_KHR_", 7) || !strncmp(name, "VK_EXT_", 7));
}

int gpu_vk_open(GpuVk *vk, const GpuVkOpts *o, char *why, size_t why_len) {
  memset(vk, 0, sizeof *vk);
  GpuVkOpts dflt = { 0 };
  if (!o) o = &dflt;
  for (uint32_t i = 0; i < o->instance_extension_count; i++)
    if (!gpu_vk_extension_allowed(o->instance_extensions[i])) {
      say(why, why_len, "refused: %s is not a core, KHR or EXT extension (vendor extensions are not used)%.0d", o->instance_extensions[i], 0);
      return 0;
    }
  int prefer = o->prefer, index = -1;
  const char *env = getenv("SNESRECOMP_GPU_DEVICE");
  if (env && *env) {
    if (!strcmp(env, "cpu")) prefer = GPU_VK_PREFER_CPU;
    else if (!strcmp(env, "gpu") || !strcmp(env, "auto")) prefer = GPU_VK_PREFER_GPU;
    else index = atoi(env);
  }
  VkApplicationInfo app = { VK_STRUCTURE_TYPE_APPLICATION_INFO, NULL, "snesrecomp", 1, "snesrecomp-gpu-ppu", 1, VK_API_VERSION_1_1 };
  VkInstanceCreateInfo ici = { VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO, NULL, 0, &app, 0, NULL, o->instance_extension_count, o->instance_extensions };
  VkResult r = vkCreateInstance(&ici, NULL, &vk->instance);
  if (r != VK_SUCCESS) { say(why, why_len, "vkCreateInstance failed (%s%d); no Vulkan loader or driver", "VkResult ", (int)r); vk->instance = NULL; return 0; }
  VkSurfaceKHR surface = o->make_surface ? o->make_surface(vk->instance, o->surface_ctx) : VK_NULL_HANDLE;
  if (o->make_surface && !surface) { say(why, why_len, "%sthe window surface could not be made%d", "", 0); gpu_vk_close(vk); return 0; }
  uint32_t n = 0;
  vkEnumeratePhysicalDevices(vk->instance, &n, NULL);
  VkPhysicalDevice *pds = calloc(n ? n : 1, sizeof *pds);
  if (!pds) { gpu_vk_close(vk); return 0; }
  vkEnumeratePhysicalDevices(vk->instance, &n, pds);
  int best = -1, best_rank = -1, ts = 0;
  uint32_t fam = 0;
  for (uint32_t i = 0; i < n; i++) {
    VkPhysicalDeviceProperties p; vkGetPhysicalDeviceProperties(pds[i], &p);
    uint32_t f; int t;
    if (p.apiVersion < VK_API_VERSION_1_1 || !pick_family(pds[i], surface, &f, &t)) continue;
    const int rank = index >= 0 ? ((int)i == index ? 100 : -1) : type_rank(p.deviceType, prefer);
    if (rank > best_rank) { best_rank = rank; best = (int)i; fam = f; ts = t; }
  }
  if (best < 0 || best_rank < 0) {
    say(why, why_len, "%sno Vulkan 1.1 device with a compute queue (%d physical devices)", index >= 0 ? "SNESRECOMP_GPU_DEVICE names no such device; " : "", (int)n);
    free(pds); if (surface) vkDestroySurfaceKHR(vk->instance, surface, NULL); gpu_vk_close(vk); return 0;
  }
  vk->phys = pds[best]; vk->queue_family = fam; vk->caps.timestamps = (uint8_t)ts;
  free(pds);
  vkGetPhysicalDeviceProperties(vk->phys, &vk->props);
  vkGetPhysicalDeviceMemoryProperties(vk->phys, &vk->mem);
  vk->timestamp_period = vk->props.limits.timestampPeriod;
  if (!vk->props.limits.timestampComputeAndGraphics) vk->caps.timestamps = 0;
  /* the extensions: recorded always, enabled only on the window path */
  uint32_t ne = 0; vkEnumerateDeviceExtensionProperties(vk->phys, NULL, &ne, NULL);
  VkExtensionProperties *ext = calloc(ne ? ne : 1, sizeof *ext);
  if (ext) vkEnumerateDeviceExtensionProperties(vk->phys, NULL, &ne, ext); else ne = 0;
  GpuVkCaps *c = &vk->caps;
  c->swapchain = (uint8_t)has_ext(ext, ne, "VK_KHR_swapchain");
  c->present_id = (uint8_t)has_ext(ext, ne, "VK_KHR_present_id"); c->present_id2 = (uint8_t)has_ext(ext, ne, "VK_KHR_present_id2");
  c->present_wait = (uint8_t)has_ext(ext, ne, "VK_KHR_present_wait"); c->present_wait2 = (uint8_t)has_ext(ext, ne, "VK_KHR_present_wait2");
  c->swapchain_maintenance1 = (uint8_t)(has_ext(ext, ne, "VK_KHR_swapchain_maintenance1") || has_ext(ext, ne, "VK_EXT_swapchain_maintenance1"));
  c->present_timing = (uint8_t)has_ext(ext, ne, "VK_EXT_present_timing");
  free(ext);
  const char *dev_ext[1]; uint32_t ndev = 0;
  if (surface) {
    if (!c->swapchain) { say(why, why_len, "%sthe device has no VK_KHR_swapchain%d", "", 0); vkDestroySurfaceKHR(vk->instance, surface, NULL); gpu_vk_close(vk); return 0; }
    dev_ext[ndev++] = "VK_KHR_swapchain";   /* the present/latency extensions join here with the swapchain step */
    vkDestroySurfaceKHR(vk->instance, surface, NULL);   /* the window step keeps its own surface */
  }
  for (uint32_t i = 0; i < ndev; i++)
    if (!gpu_vk_extension_allowed(dev_ext[i])) {
      say(why, why_len, "refused: %s is not a core, KHR or EXT extension%.0d", dev_ext[i], 0); gpu_vk_close(vk); return 0;
    }
  const float prio = 1.0f;
  VkDeviceQueueCreateInfo qci = { VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO, NULL, 0, vk->queue_family, 1, &prio };
  VkDeviceCreateInfo dci = { VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, NULL, 0, 1, &qci, 0, NULL, ndev, ndev ? dev_ext : NULL, NULL };
  r = vkCreateDevice(vk->phys, &dci, NULL, &vk->device);
  if (r != VK_SUCCESS) { vk->device = NULL; say(why, why_len, "vkCreateDevice failed on %s (VkResult %d)", vk->props.deviceName, (int)r); gpu_vk_close(vk); return 0; }
  vkGetDeviceQueue(vk->device, vk->queue_family, 0, &vk->queue);
  VkCommandPoolCreateInfo pci = { VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO, NULL, VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT, vk->queue_family };
  if (vkCreateCommandPool(vk->device, &pci, NULL, &vk->pool) != VK_SUCCESS) { vk->pool = VK_NULL_HANDLE; say(why, why_len, "%svkCreateCommandPool failed%d", "", 0); gpu_vk_close(vk); return 0; }
  return 1;
}

void gpu_vk_close(GpuVk *vk) {
  if (vk->device) {
    vkDeviceWaitIdle(vk->device);
    if (vk->pool) vkDestroyCommandPool(vk->device, vk->pool, NULL);
    vkDestroyDevice(vk->device, NULL);
  }
  if (vk->instance) vkDestroyInstance(vk->instance, NULL);
  memset(vk, 0, sizeof *vk);
}

static int memory_type(const GpuVk *vk, uint32_t bits, VkMemoryPropertyFlags want, VkMemoryPropertyFlags nice) {
  int fallback = -1;
  for (uint32_t i = 0; i < vk->mem.memoryTypeCount; i++) {
    if (!(bits & (1u << i))) continue;
    const VkMemoryPropertyFlags f = vk->mem.memoryTypes[i].propertyFlags;
    if ((f & want) != want) continue;
    if ((f & nice) == nice) return (int)i;
    if (fallback < 0) fallback = (int)i;
  }
  return fallback;
}

int gpu_vk_buffer(GpuVk *vk, GpuVkBuffer *b, VkDeviceSize size, int readback) {
  memset(b, 0, sizeof *b);
  VkBufferCreateInfo bci = { VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, NULL, 0, size, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, VK_SHARING_MODE_EXCLUSIVE, 0, NULL };
  if (vkCreateBuffer(vk->device, &bci, NULL, &b->buffer) != VK_SUCCESS) { b->buffer = VK_NULL_HANDLE; return 0; }
  VkMemoryRequirements req; vkGetBufferMemoryRequirements(vk->device, b->buffer, &req);
  const VkMemoryPropertyFlags want = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
  const int t = memory_type(vk, req.memoryTypeBits, want, readback ? VK_MEMORY_PROPERTY_HOST_CACHED_BIT : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
  VkMemoryAllocateInfo mai = { VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, NULL, req.size, (uint32_t)t };
  if (t < 0 || vkAllocateMemory(vk->device, &mai, NULL, &b->memory) != VK_SUCCESS) { b->memory = VK_NULL_HANDLE; gpu_vk_buffer_free(vk, b); return 0; }
  if (vkBindBufferMemory(vk->device, b->buffer, b->memory, 0) != VK_SUCCESS || vkMapMemory(vk->device, b->memory, 0, VK_WHOLE_SIZE, 0, &b->map) != VK_SUCCESS) {
    b->map = NULL; gpu_vk_buffer_free(vk, b); return 0;
  }
  b->size = size;
  memset(b->map, 0, (size_t)size);
  return 1;
}

void gpu_vk_buffer_free(GpuVk *vk, GpuVkBuffer *b) {
  if (b->map) vkUnmapMemory(vk->device, b->memory);
  if (b->buffer) vkDestroyBuffer(vk->device, b->buffer, NULL);
  if (b->memory) vkFreeMemory(vk->device, b->memory, NULL);
  memset(b, 0, sizeof *b);
}

int gpu_vk_compute(GpuVk *vk, GpuVkCompute *c, const uint32_t *spirv, size_t spirv_bytes, unsigned nbuffers, const GpuVkBuffer *buffers, uint32_t push_bytes) {
  memset(c, 0, sizeof *c);
  enum { MAXB = 8 };
  if (nbuffers > MAXB) return 0;
  VkShaderModuleCreateInfo smi = { VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO, NULL, 0, spirv_bytes, spirv };
  if (vkCreateShaderModule(vk->device, &smi, NULL, &c->module) != VK_SUCCESS) { c->module = VK_NULL_HANDLE; return 0; }
  VkDescriptorSetLayoutBinding bind[MAXB];
  for (unsigned i = 0; i < nbuffers; i++) bind[i] = (VkDescriptorSetLayoutBinding){ i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, NULL };
  VkDescriptorSetLayoutCreateInfo dli = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO, NULL, 0, nbuffers, bind };
  VkPushConstantRange pr = { VK_SHADER_STAGE_COMPUTE_BIT, 0, push_bytes };
  VkPipelineLayoutCreateInfo pli = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO, NULL, 0, 1, &c->set_layout, push_bytes ? 1u : 0u, push_bytes ? &pr : NULL };
  VkDescriptorPoolSize ps = { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, nbuffers };
  VkDescriptorPoolCreateInfo dpi = { VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO, NULL, 0, 1, 1, &ps };
  if (vkCreateDescriptorSetLayout(vk->device, &dli, NULL, &c->set_layout) != VK_SUCCESS) { c->set_layout = VK_NULL_HANDLE; goto fail; }
  if (vkCreatePipelineLayout(vk->device, &pli, NULL, &c->layout) != VK_SUCCESS) { c->layout = VK_NULL_HANDLE; goto fail; }
  VkComputePipelineCreateInfo cpi = { VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO, NULL, 0,
    { VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, NULL, 0, VK_SHADER_STAGE_COMPUTE_BIT, c->module, "main", NULL }, c->layout, VK_NULL_HANDLE, -1 };
  if (vkCreateComputePipelines(vk->device, VK_NULL_HANDLE, 1, &cpi, NULL, &c->pipeline) != VK_SUCCESS) { c->pipeline = VK_NULL_HANDLE; goto fail; }
  if (vkCreateDescriptorPool(vk->device, &dpi, NULL, &c->dpool) != VK_SUCCESS) { c->dpool = VK_NULL_HANDLE; goto fail; }
  VkDescriptorSetAllocateInfo dai = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO, NULL, c->dpool, 1, &c->set_layout };
  if (vkAllocateDescriptorSets(vk->device, &dai, &c->set) != VK_SUCCESS) goto fail;
  VkDescriptorBufferInfo bi[MAXB]; VkWriteDescriptorSet w[MAXB];
  for (unsigned i = 0; i < nbuffers; i++) {
    bi[i] = (VkDescriptorBufferInfo){ buffers[i].buffer, 0, VK_WHOLE_SIZE };
    w[i] = (VkWriteDescriptorSet){ VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, NULL, c->set, i, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, NULL, &bi[i], NULL };
  }
  vkUpdateDescriptorSets(vk->device, nbuffers, w, 0, NULL);
  return 1;
fail:
  gpu_vk_compute_free(vk, c);
  return 0;
}

void gpu_vk_compute_free(GpuVk *vk, GpuVkCompute *c) {
  if (c->dpool) vkDestroyDescriptorPool(vk->device, c->dpool, NULL);
  if (c->pipeline) vkDestroyPipeline(vk->device, c->pipeline, NULL);
  if (c->layout) vkDestroyPipelineLayout(vk->device, c->layout, NULL);
  if (c->set_layout) vkDestroyDescriptorSetLayout(vk->device, c->set_layout, NULL);
  if (c->module) vkDestroyShaderModule(vk->device, c->module, NULL);
  memset(c, 0, sizeof *c);
}
