#pragma once
#include "common.h"
#include <vulkan/vulkan.h>
// A single queue with two storage buffers. fd=-1 selects resident memory, -2 requests export.
typedef struct {
    VkBuffer buffer;
    VkDeviceMemory memory;
    unsigned *map;
    size_t size;
    int fd;
} Storage;
typedef struct {
    VkPhysicalDevice pd;
    VkInstance instance;
    VkDevice dev;
    VkQueue queue;
    uint32_t family;
    VkCommandPool pool;
    VkCommandBuffer cmd;
    VkDescriptorSetLayout layout;
    VkDescriptorPool descriptors;
    VkDescriptorSet set;
    VkPipelineLayout pl;
    VkPipeline pipeline;
    VkPhysicalDeviceMemoryProperties mem;
    int foreign, record_push;
    uint32_t push[16];
} Compute;
void vk_start(Compute *c);
void vk_shader(Compute *c, const char *path);
void vk_storage(Compute *c, Storage *s, size_t bytes, int fd);
void vk_record(Compute *c, Storage *a, Storage *b, unsigned x, unsigned y, unsigned rounds);
void vk_run(Compute *c);
void vk_drop(Compute *c, Storage *s);
void vk_end(Compute *c);
