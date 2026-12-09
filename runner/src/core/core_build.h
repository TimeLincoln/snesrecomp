/* core_build.h: the build switch of the new timing core (spec.md 9.4). The new core compiles only with -DSNESRECOMP_NEW_CORE
 * (CMake option SNESRECOMP_NEW_CORE, default OFF); without it every core .c file is an empty translation unit and the default build is
 * the old core, unchanged. Headers are always safe to include. */
#ifndef CORE_BUILD_H
#define CORE_BUILD_H
#endif
