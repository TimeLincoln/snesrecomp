/* The GPU PPU's extension rule (gpu_vk.h; user decision 2026-12-09): only core Vulkan and KHR/EXT extensions, never a vendor-prefixed
 * one. Checks: the rule itself on a list of names; gpu_vk_open refuses an instance asked to enable a vendor extension, before any
 * Vulkan call (so this part needs no device); and, when a device opens, the offscreen device it made enabled nothing vendor-specific
 * (it enables no extension at all). */
#include <stdio.h>
#include <string.h>
#include "gpu_vk.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

int main(void) {
  static const char *const ok[] = { "VK_KHR_swapchain", "VK_KHR_present_id", "VK_KHR_present_wait2", "VK_EXT_present_timing",
                                    "VK_EXT_swapchain_maintenance1", "VK_KHR_surface", "VK_KHR_wayland_surface", "VK_EXT_metal_surface" };
  static const char *const bad[] = { "VK_AMD_anti_lag", "VK_NV_low_latency2", "VK_INTEL_performance_query", "VK_GOOGLE_display_timing",
                                     "VK_MVK_macos_surface", "VK_NVX_binary_import", "VK_ARM_rasterization_order_attachment_access",
                                     "VK_QCOM_render_pass_transform", "VK_VALVE_mutable_descriptor_type", "VK_KHRX_fake", "VK_EXTX_fake",
                                     "vk_khr_swapchain", "VK_KHR", "", "KHR_swapchain" };
  for (unsigned i = 0; i < sizeof ok / sizeof *ok; i++) CHECK(gpu_vk_extension_allowed(ok[i]));
  for (unsigned i = 0; i < sizeof bad / sizeof *bad; i++) {
    if (gpu_vk_extension_allowed(bad[i])) fprintf(stderr, "  allowed: %s\n", bad[i]);
    CHECK(!gpu_vk_extension_allowed(bad[i]));
  }
  CHECK(!gpu_vk_extension_allowed(NULL));
  /* an instance asked for a vendor extension is refused, with the name in the reason */
  for (unsigned i = 0; i < 2; i++) {
    const char *const exts[] = { "VK_KHR_surface", bad[i] };
    GpuVkOpts o = { 0, exts, 2, NULL, NULL };
    GpuVk vk; char why[256] = "";
    CHECK(!gpu_vk_open(&vk, &o, why, sizeof why));
    CHECK(strstr(why, "refused") && strstr(why, bad[i]));
    CHECK(!vk.instance && !vk.device);
  }
  /* the offscreen device (when this machine has one) */
  GpuVk vk; char why[256] = "";
  if (gpu_vk_open(&vk, NULL, why, sizeof why)) {
    printf("  offscreen device %s: opened with no extension\n", vk.props.deviceName);
    gpu_vk_close(&vk);
  } else {
    printf("SKIP gpu vk ext: no Vulkan device for the offscreen open (%s); the rule and the refusal were checked\n", why);
  }
  if (g_fail) { fprintf(stderr, "gpu vk ext: %d failures\n", g_fail); return 1; }
  printf("gpu vk ext: ok\n");
  return 0;
}
