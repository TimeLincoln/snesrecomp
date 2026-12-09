# GPU PPU (raw Vulkan; designs/vulkan-ppu.md, runner/src/gpu/gpu_ppu.h): optional, OFF by default. With it ON, a target gets the GPU PPU
# module, its pass A shader (GLSL compiled to SPIR-V by glslc at build time, embedded as a C array), SNESRECOMP_GPU_PPU=1 and the Vulkan
# loader; core_run then takes --gpu-ppu off|on|verify. Needs SNESRECOMP_NEW_CORE (the module draws the new core's field capture) and, at
# build time, the Vulkan headers/loader and glslc. When any of them is missing the option is refused with a warning and the target builds
# without it (the software drawer draws; nothing else changes). No other dependency.
include_guard(GLOBAL)
option(SNESRECOMP_GPU_PPU "Build the GPU PPU (raw Vulkan; needs SNESRECOMP_NEW_CORE, Vulkan headers/loader and glslc)" OFF)
set(SNESRECOMP_GPU_PPU_ROOT "${CMAKE_CURRENT_LIST_DIR}/src/gpu")

function(snesrecomp_target_gpu_ppu target)
    if(NOT SNESRECOMP_GPU_PPU)
        return()
    endif()
    if(NOT SNESRECOMP_NEW_CORE)
        message(WARNING "SNESRECOMP_GPU_PPU needs SNESRECOMP_NEW_CORE: ${target} is built without the GPU PPU")
        return()
    endif()
    find_package(Vulkan QUIET COMPONENTS glslc)
    if(NOT Vulkan_FOUND OR NOT Vulkan_GLSLC_EXECUTABLE)
        message(WARNING "SNESRECOMP_GPU_PPU: the Vulkan headers/loader or glslc were not found: ${target} is built without the GPU PPU")
        return()
    endif()
    set(gen "${CMAKE_CURRENT_BINARY_DIR}/gpu_ppu_gen")
    add_custom_command(
        OUTPUT "${gen}/ppu_pass_a.spv.inc"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${gen}"
        COMMAND ${Vulkan_GLSLC_EXECUTABLE} --target-env=vulkan1.1 -O -mfmt=c "${SNESRECOMP_GPU_PPU_ROOT}/shaders/ppu_pass_a.comp" -o "${gen}/ppu_pass_a.spv.inc"
        DEPENDS "${SNESRECOMP_GPU_PPU_ROOT}/shaders/ppu_pass_a.comp"
        COMMENT "glslc: GPU PPU pass A"
        VERBATIM)
    target_sources(${target} PRIVATE
        "${SNESRECOMP_GPU_PPU_ROOT}/gpu_ppu.c"
        "${SNESRECOMP_GPU_PPU_ROOT}/gpu_vk.c"
        "${gen}/ppu_pass_a.spv.inc")
    target_include_directories(${target} PRIVATE "${SNESRECOMP_GPU_PPU_ROOT}" "${gen}" "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src/snes")
    target_compile_definitions(${target} PRIVATE SNESRECOMP_GPU_PPU=1)
    target_link_libraries(${target} PRIVATE Vulkan::Vulkan)
endfunction()
