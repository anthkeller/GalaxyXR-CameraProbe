#pragma once
// Compatibility declarations for XR_ANDROID_depth_texture, revision 1.
// ABI values cross-checked with Android XR extension documentation and Chromium
// third_party/openxr/dev/xr_android.h (83d47094829c7531a6e4823b7d7e461ab2385867).
// No implementation here; all functions are resolved from the active runtime.
#include <openxr/openxr.h>
#ifndef XR_ANDROID_depth_texture
#define XR_ANDROID_depth_texture 1
XR_DEFINE_HANDLE(XrDepthSwapchainANDROID)
constexpr XrStructureType XR_TYPE_DEPTH_SWAPCHAIN_CREATE_INFO_ANDROID = static_cast<XrStructureType>(1000702000);
constexpr XrStructureType XR_TYPE_DEPTH_VIEW_ANDROID = static_cast<XrStructureType>(1000702001);
constexpr XrStructureType XR_TYPE_DEPTH_ACQUIRE_INFO_ANDROID = static_cast<XrStructureType>(1000702002);
constexpr XrStructureType XR_TYPE_DEPTH_ACQUIRE_RESULT_ANDROID = static_cast<XrStructureType>(1000702003);
constexpr XrStructureType XR_TYPE_SYSTEM_DEPTH_TRACKING_PROPERTIES_ANDROID = static_cast<XrStructureType>(1000702004);
constexpr XrStructureType XR_TYPE_DEPTH_SWAPCHAIN_IMAGE_ANDROID = static_cast<XrStructureType>(1000702005);
constexpr XrResult XR_ERROR_DEPTH_NOT_AVAILABLE_ANDROID = static_cast<XrResult>(-1000702000);
enum XrDepthCameraResolutionANDROID {
  XR_DEPTH_CAMERA_RESOLUTION_80x80_ANDROID=0,
  XR_DEPTH_CAMERA_RESOLUTION_160x160_ANDROID=1,
  XR_DEPTH_CAMERA_RESOLUTION_320x320_ANDROID=2,
  XR_DEPTH_CAMERA_RESOLUTION_MAX_ENUM_ANDROID=0x7fffffff
};
using XrDepthSwapchainCreateFlagsANDROID=XrFlags64;
constexpr XrDepthSwapchainCreateFlagsANDROID XR_DEPTH_SWAPCHAIN_CREATE_SMOOTH_DEPTH_IMAGE_BIT_ANDROID=1;
constexpr XrDepthSwapchainCreateFlagsANDROID XR_DEPTH_SWAPCHAIN_CREATE_SMOOTH_CONFIDENCE_IMAGE_BIT_ANDROID=2;
constexpr XrDepthSwapchainCreateFlagsANDROID XR_DEPTH_SWAPCHAIN_CREATE_RAW_DEPTH_IMAGE_BIT_ANDROID=4;
constexpr XrDepthSwapchainCreateFlagsANDROID XR_DEPTH_SWAPCHAIN_CREATE_RAW_CONFIDENCE_IMAGE_BIT_ANDROID=8;
struct XrDepthSwapchainCreateInfoANDROID {
  XrStructureType type; const void* next;
  XrDepthCameraResolutionANDROID resolution;
  XrDepthSwapchainCreateFlagsANDROID createFlags;
};
struct XrDepthSwapchainImageANDROID {
  XrStructureType type; void* next;
  const float* rawDepthImage;
  const uint8_t* rawDepthConfidenceImage;
  const float* smoothDepthImage;
  const uint8_t* smoothDepthConfidenceImage;
};
struct XrDepthAcquireInfoANDROID {
  XrStructureType type; const void* next; XrSpace space; XrTime displayTime;
};
struct XrDepthViewANDROID {
  XrStructureType type; const void* next; XrFovf fov; XrPosef pose;
};
struct XrDepthAcquireResultANDROID {
  XrStructureType type; const void* next; uint32_t acquiredIndex;
  XrTime exposureTimestamp; XrDepthViewANDROID views[2];
};
struct XrSystemDepthTrackingPropertiesANDROID {
  XrStructureType type; void* next; XrBool32 supportsDepthTracking;
};
using PFN_xrCreateDepthSwapchainANDROID = XrResult (XRAPI_PTR *)(XrSession,const XrDepthSwapchainCreateInfoANDROID*,XrDepthSwapchainANDROID*);
using PFN_xrDestroyDepthSwapchainANDROID = XrResult (XRAPI_PTR *)(XrDepthSwapchainANDROID);
using PFN_xrEnumerateDepthSwapchainImagesANDROID = XrResult (XRAPI_PTR *)(XrDepthSwapchainANDROID,uint32_t,uint32_t*,XrDepthSwapchainImageANDROID*);
using PFN_xrEnumerateDepthResolutionsANDROID = XrResult (XRAPI_PTR *)(XrSession,uint32_t,uint32_t*,XrDepthCameraResolutionANDROID*);
using PFN_xrAcquireDepthSwapchainImagesANDROID = XrResult (XRAPI_PTR *)(XrDepthSwapchainANDROID,const XrDepthAcquireInfoANDROID*,XrDepthAcquireResultANDROID*);
#endif
