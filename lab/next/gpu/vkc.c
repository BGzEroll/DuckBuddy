#include "vkc.h"
#define DMA VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT
static int has(VkExtensionProperties *p, int n, const char *key) {
    for (int i = 0; i < n; i++)
        if (!strcmp(p[i].extensionName, key))
            return 1;
    return 0;
}
void vk_start(Compute *c) {
    VkApplicationInfo app = {.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO,
                             .apiVersion = VK_API_VERSION_1_2};
    CHECK(vkCreateInstance(&(VkInstanceCreateInfo){.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO,
                                                   .pApplicationInfo = &app},
                           NULL, &c->instance));
    uint32_t n = 1;
    CHECK(vkEnumeratePhysicalDevices(c->instance, &n, &c->pd));
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(c->pd, &props);
    printf("# %s\n", props.deviceName);
    REQUIRE(strstr(props.deviceName, "PowerVR"));
    vkGetPhysicalDeviceMemoryProperties(c->pd, &c->mem);
    VkQueueFamilyProperties families[16];
    n = 16;
    vkGetPhysicalDeviceQueueFamilyProperties(c->pd, &n, families);
    for (c->family = 0; c->family < n; c->family++)
        if (families[c->family].queueFlags & VK_QUEUE_COMPUTE_BIT)
            break;
    REQUIRE(c->family < n);
    VkExtensionProperties ex[512];
    n = 512;
    CHECK(vkEnumerateDeviceExtensionProperties(c->pd, NULL, &n, ex));
    const char *extensions[] = {"VK_KHR_external_memory_fd", "VK_EXT_external_memory_dma_buf",
                                "VK_EXT_queue_family_foreign"};
    c->foreign = has(ex, n, extensions[2]);
    VkExternalBufferProperties ext = {.sType = VK_STRUCTURE_TYPE_EXTERNAL_BUFFER_PROPERTIES};
    vkGetPhysicalDeviceExternalBufferProperties(
        c->pd,
        &(VkPhysicalDeviceExternalBufferInfo){.sType =
                                                  VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_BUFFER_INFO,
                                              .usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                                              .handleType = DMA},
        &ext);
    printf("# dma flags=%x compatible=%x foreign=%d\n",
           ext.externalMemoryProperties.externalMemoryFeatures,
           ext.externalMemoryProperties.compatibleHandleTypes, c->foreign);
    float pri = 1;
    VkDeviceQueueCreateInfo qi = {.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
                                  .queueFamilyIndex = c->family,
                                  .queueCount = 1,
                                  .pQueuePriorities = &pri};
    VkPhysicalDeviceShaderFloat16Int8Features f = {
        .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_FLOAT16_INT8_FEATURES,
        .shaderFloat16 = VK_TRUE};
    CHECK(vkCreateDevice(c->pd,
                         &(VkDeviceCreateInfo){.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,
                                               .pNext = &f,
                                               .queueCreateInfoCount = 1,
                                               .pQueueCreateInfos = &qi,
                                               .enabledExtensionCount = 2 + c->foreign,
                                               .ppEnabledExtensionNames = extensions},
                         NULL, &c->dev));
    vkGetDeviceQueue(c->dev, c->family, 0, &c->queue);
    CHECK(vkCreateCommandPool(
        c->dev,
        &(VkCommandPoolCreateInfo){.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
                                   .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
                                   .queueFamilyIndex = c->family},
        NULL, &c->pool));
    CHECK(vkAllocateCommandBuffers(
        c->dev,
        &(VkCommandBufferAllocateInfo){.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
                                       .commandPool = c->pool,
                                       .commandBufferCount = 1},
        &c->cmd));
    VkDescriptorSetLayoutBinding bind[2] = {0};
    for (int i = 0; i < 2; i++)
        bind[i] = (VkDescriptorSetLayoutBinding){i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
                                                 VK_SHADER_STAGE_COMPUTE_BIT, NULL};
    CHECK(vkCreateDescriptorSetLayout(
        c->dev,
        &(VkDescriptorSetLayoutCreateInfo){.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
                                           .bindingCount = 2,
                                           .pBindings = bind},
        NULL, &c->layout));
    VkDescriptorPoolSize size = {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2};
    CHECK(vkCreateDescriptorPool(
        c->dev,
        &(VkDescriptorPoolCreateInfo){.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
                                      .maxSets = 1,
                                      .poolSizeCount = 1,
                                      .pPoolSizes = &size},
        NULL, &c->descriptors));
    CHECK(vkAllocateDescriptorSets(
        c->dev,
        &(VkDescriptorSetAllocateInfo){.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
                                       .descriptorPool = c->descriptors,
                                       .descriptorSetCount = 1,
                                       .pSetLayouts = &c->layout},
        &c->set));
    CHECK(vkCreatePipelineLayout(
        c->dev,
        &(VkPipelineLayoutCreateInfo){.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
                                      .setLayoutCount = 1,
                                      .pSetLayouts = &c->layout,
                                      .pushConstantRangeCount = 1,
                                      .pPushConstantRanges =
                                          &(VkPushConstantRange){VK_SHADER_STAGE_COMPUTE_BIT, 0, 64}},
        NULL, &c->pl));
}
void vk_shader(Compute *c, const char *path) {
    FILE *f = fopen(path, "rb");
    REQUIRE(f);
    fseek(f, 0, SEEK_END);
    size_t len = ftell(f);
    rewind(f);
    uint32_t *data = malloc(len);
    REQUIRE(fread(data, 1, len, f) == len);
    fclose(f);
    VkShaderModule mod;
    CHECK(vkCreateShaderModule(
        c->dev,
        &(VkShaderModuleCreateInfo){
            .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO, .codeSize = len, .pCode = data},
        NULL, &mod));
    free(data);
    if (c->pipeline)
        vkDestroyPipeline(c->dev, c->pipeline, NULL);
    VkComputePipelineCreateInfo info = {
        .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
        .layout = c->pl,
        .stage = {.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
                  .stage = VK_SHADER_STAGE_COMPUTE_BIT,
                  .module = mod,
                  .pName = "main"}};
    CHECK(vkCreateComputePipelines(c->dev, 0, 1, &info, NULL, &c->pipeline));
    vkDestroyShaderModule(c->dev, mod, NULL);
}
void vk_storage(Compute *c, Storage *s, size_t bytes, int fd) {
    s->size = bytes;
    s->fd = fd;
    VkExternalMemoryBufferCreateInfo ext = {
        .sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO, .handleTypes = DMA};
    VkBufferCreateInfo bi = {.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
                             .pNext = fd == -1 ? NULL : &ext,
                             .size = bytes,
                             .usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT};
    CHECK(vkCreateBuffer(c->dev, &bi, NULL, &s->buffer));
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(c->dev, s->buffer, &req);
    VkMemoryDedicatedAllocateInfo dedicated = {.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO,
                                               .buffer = s->buffer};
    VkImportMemoryFdInfoKHR in = {
        .sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR, .handleType = DMA, .pNext = &dedicated};
    VkExportMemoryAllocateInfo out = {
        .sType = VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO, .handleTypes = DMA, .pNext = &dedicated};
    if (fd >= 0) {
        PFN_vkGetMemoryFdPropertiesKHR query =
            (void *)vkGetDeviceProcAddr(c->dev, "vkGetMemoryFdPropertiesKHR");
        VkMemoryFdPropertiesKHR p = {.sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR};
        CHECK(query(c->dev, DMA, fd, &p));
        req.memoryTypeBits &= p.memoryTypeBits;
        in.fd = dup(fd);
        off_t cap = lseek(fd, 0, SEEK_END);
        lseek(fd, 0, SEEK_SET);
        printf("# imported fd size=%ld required=%ld align=%ld types=%x\n", cap, req.size, req.alignment,
               req.memoryTypeBits);
        REQUIRE(cap >= 0 && (size_t)cap >= req.size);
    }
    VkMemoryPropertyFlags need =
        fd >= 0 ? 0 : VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    unsigned t = 0;
    for (; t < c->mem.memoryTypeCount; t++)
        if ((req.memoryTypeBits & (1u << t)) && (c->mem.memoryTypes[t].propertyFlags & need) == need)
            break;
    REQUIRE(t < c->mem.memoryTypeCount);
    VkMemoryAllocateInfo ai = {.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
                               .allocationSize = req.size,
                               .memoryTypeIndex = t};
    if (fd >= 0)
        ai.pNext = &in;
    if (fd == -2)
        ai.pNext = &out;
    CHECK(vkAllocateMemory(c->dev, &ai, NULL, &s->memory));
    CHECK(vkBindBufferMemory(c->dev, s->buffer, s->memory, 0));
    if (fd == -2) {
        PFN_vkGetMemoryFdKHR get = (void *)vkGetDeviceProcAddr(c->dev, "vkGetMemoryFdKHR");
        CHECK(get(c->dev,
                  &(VkMemoryGetFdInfoKHR){.sType = VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR,
                                          .memory = s->memory,
                                          .handleType = DMA},
                  &s->fd));
    }
    if (fd == -1)
        CHECK(vkMapMemory(c->dev, s->memory, 0, bytes, 0, (void **)&s->map));
}
static void ownership(Compute *c, Storage *a, Storage *b, int acquire) {
    VkBufferMemoryBarrier bar[2] = {0};
    uint32_t foreign = c->foreign ? VK_QUEUE_FAMILY_FOREIGN_EXT : VK_QUEUE_FAMILY_EXTERNAL;
    for (int i = 0; i < 2; i++) {
        Storage *s = i ? b : a;
        uint32_t x = s->fd < 0 ? VK_QUEUE_FAMILY_IGNORED : foreign,
                 y = s->fd < 0 ? VK_QUEUE_FAMILY_IGNORED : c->family;
        VkAccessFlags gpu = i ? VK_ACCESS_SHADER_WRITE_BIT : VK_ACCESS_SHADER_READ_BIT;
        bar[i] = (VkBufferMemoryBarrier){.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER,
                                         .srcQueueFamilyIndex = acquire ? x : y,
                                         .dstQueueFamilyIndex = acquire ? y : x,
                                         .buffer = s->buffer,
                                         .size = VK_WHOLE_SIZE,
                                         .srcAccessMask = acquire ? VK_ACCESS_HOST_WRITE_BIT : gpu,
                                         .dstAccessMask = acquire ? gpu : VK_ACCESS_HOST_READ_BIT};
    }
    vkCmdPipelineBarrier(c->cmd,
                         acquire ? VK_PIPELINE_STAGE_HOST_BIT : VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         acquire ? VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT : VK_PIPELINE_STAGE_HOST_BIT, 0,
                         0, NULL, 2, bar, 0, NULL);
}
void vk_record(Compute *c, Storage *a, Storage *b, unsigned x, unsigned y, unsigned rounds) {
    VkDescriptorBufferInfo db[2] = {{a->buffer, 0, a->size}, {b->buffer, 0, b->size}};
    VkWriteDescriptorSet write[2] = {0};
    for (int i = 0; i < 2; i++)
        write[i] = (VkWriteDescriptorSet){.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
                                          .dstSet = c->set,
                                          .dstBinding = i,
                                          .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                                          .descriptorCount = 1,
                                          .pBufferInfo = db + i};
    vkUpdateDescriptorSets(c->dev, 2, write, 0, NULL);
    CHECK(vkBeginCommandBuffer(
        c->cmd, &(VkCommandBufferBeginInfo){.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO}));
    vkCmdBindPipeline(c->cmd, VK_PIPELINE_BIND_POINT_COMPUTE, c->pipeline);
    vkCmdBindDescriptorSets(c->cmd, VK_PIPELINE_BIND_POINT_COMPUTE, c->pl, 0, 1, &c->set, 0, NULL);
    if (c->record_push)
        vkCmdPushConstants(c->cmd, c->pl, VK_SHADER_STAGE_COMPUTE_BIT, 0, 64, c->push);
    ownership(c, a, b, 1);
    for (unsigned i = 0; i < rounds; i++) {
        if (i)
            vkCmdPipelineBarrier(c->cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                                 VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 0, NULL, 0, NULL, 0, NULL);
        vkCmdDispatch(c->cmd, x, y, 1);
    }
    ownership(c, a, b, 0);
    CHECK(vkEndCommandBuffer(c->cmd));
}
void vk_run(Compute *c) {
    CHECK(vkQueueSubmit(c->queue, 1,
                        &(VkSubmitInfo){.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
                                        .commandBufferCount = 1,
                                        .pCommandBuffers = &c->cmd},
                        0));
    CHECK(vkQueueWaitIdle(c->queue));
}
void vk_drop(Compute *c, Storage *s) {
    if (s->map)
        vkUnmapMemory(c->dev, s->memory);
    vkDestroyBuffer(c->dev, s->buffer, NULL);
    vkFreeMemory(c->dev, s->memory, NULL);
}
void vk_end(Compute *c) {
    vkDestroyCommandPool(c->dev, c->pool, NULL);
    vkDestroyDescriptorPool(c->dev, c->descriptors, NULL);
    vkDestroyPipeline(c->dev, c->pipeline, NULL);
    vkDestroyPipelineLayout(c->dev, c->pl, NULL);
    vkDestroyDescriptorSetLayout(c->dev, c->layout, NULL);
    vkDestroyDevice(c->dev, NULL);
    vkDestroyInstance(c->instance, NULL);
}
