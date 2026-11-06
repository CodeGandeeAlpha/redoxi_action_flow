#pragma once
#if defined _WIN32 || defined __CYGWIN__
#ifdef REDOXI_INFERENCE_RDK_BUILDING_LIBRARY
#define REDOXI_INFERENCE_RDK_PUBLIC __declspec(dllexport)
#else
#define REDOXI_INFERENCE_RDK_PUBLIC __declspec(dllimport)
#endif
#else
#define REDOXI_INFERENCE_RDK_PUBLIC __attribute__((visibility("default")))
#endif
