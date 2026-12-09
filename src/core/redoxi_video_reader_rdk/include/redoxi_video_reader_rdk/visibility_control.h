#pragma once

#if defined _WIN32 || defined __CYGWIN__
#ifdef REDOXI_VIDEO_READER_RDK_BUILDING_LIBRARY
#define REDOXI_VIDEO_READER_RDK_PUBLIC __declspec(dllexport)
#else
#define REDOXI_VIDEO_READER_RDK_PUBLIC __declspec(dllimport)
#endif
#else
#define REDOXI_VIDEO_READER_RDK_PUBLIC __attribute__((visibility("default")))
#endif
