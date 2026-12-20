#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vulkan/vulkan.h>
#define VK(x)                                                                                           \
    do {                                                                                                \
        VkResult rc = (x);                                                                              \
        if (rc) {                                                                                       \
            fprintf(stderr, "%s %d\n", #x, rc);                                                         \
            exit(1);                                                                                    \
        }                                                                                               \
    } while (0)
static void gl_test(void) {
    EGLDisplay d = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL);
    if (!eglInitialize(d, NULL, NULL)) {
        fprintf(stderr, "egl init %x\n", eglGetError());
        exit(1);
    }
    EGLConfig cfg;
    EGLint n;
    EGLint attr[] = {EGL_SURFACE_TYPE,
                     EGL_PBUFFER_BIT,
                     EGL_RENDERABLE_TYPE,
                     EGL_OPENGL_ES3_BIT,
                     EGL_RED_SIZE,
                     8,
                     EGL_GREEN_SIZE,
                     8,
                     EGL_BLUE_SIZE,
                     8,
                     EGL_NONE};
    if (!eglChooseConfig(d, attr, &cfg, 1, &n) || !n)
        exit(2);
    EGLContext ctx =
        eglCreateContext(d, cfg, EGL_NO_CONTEXT, (EGLint[]){EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE});
    EGLSurface surf =
        eglCreatePbufferSurface(d, cfg, (EGLint[]){EGL_WIDTH, 256, EGL_HEIGHT, 256, EGL_NONE});
    if (!eglMakeCurrent(d, surf, surf, ctx))
        exit(3);
    glClearColor(.25f, .5f, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    unsigned char pix[4];
    glReadPixels(20, 20, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, pix);
    printf("GLES %s %s RGB=%u,%u,%u err=%x\n", glGetString(GL_RENDERER), glGetString(GL_VERSION), pix[0],
           pix[1], pix[2], glGetError());
    if (pix[0] != 64 || pix[1] != 128 || pix[2] != 255)
        exit(4);
    eglMakeCurrent(d, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    eglDestroySurface(d, surf);
    eglDestroyContext(d, ctx);
    eglTerminate(d);
}
static void vk_test(void) {
    VkInstance inst;
    VK(vkCreateInstance(&(VkInstanceCreateInfo){.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO}, NULL,
                        &inst));
    uint32_t n = 1;
    VkPhysicalDevice pd;
    VK(vkEnumeratePhysicalDevices(inst, &n, &pd));
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(pd, &props);
    VkQueueFamilyProperties queues[16];
    n = 16;
    vkGetPhysicalDeviceQueueFamilyProperties(pd, &n, queues);
    uint32_t index = 0;
    while (index < n && !(queues[index].queueFlags & VK_QUEUE_COMPUTE_BIT))
        index++;
    if (index == n)
        exit(5);
    float pri = 1;
    VkDeviceQueueCreateInfo qi = {.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
                                  .queueFamilyIndex = index,
                                  .queueCount = 1,
                                  .pQueuePriorities = &pri};
    VkDevice d;
    VK(vkCreateDevice(pd,
                      &(VkDeviceCreateInfo){.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,
                                            .queueCreateInfoCount = 1,
                                            .pQueueCreateInfos = &qi},
                      NULL, &d));
    VkQueue q;
    vkGetDeviceQueue(d, index, 0, &q);
    VkBuffer buf;
    VK(vkCreateBuffer(d,
                      &(VkBufferCreateInfo){.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
                                            .size = 1 << 20,
                                            .usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT},
                      NULL, &buf));
    VkPhysicalDeviceMemoryProperties mem;
    vkGetPhysicalDeviceMemoryProperties(pd, &mem);
    VkMemoryRequirements r;
    vkGetBufferMemoryRequirements(d, buf, &r);
    unsigned mt = 0, flags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    for (; mt < mem.memoryTypeCount; mt++)
        if ((r.memoryTypeBits >> mt & 1) && (mem.memoryTypes[mt].propertyFlags & flags) == flags)
            break;
    if (mt == mem.memoryTypeCount)
        exit(6);
    VkDeviceMemory allocation;
    VK(vkAllocateMemory(d,
                        &(VkMemoryAllocateInfo){.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
                                                .allocationSize = r.size,
                                                .memoryTypeIndex = mt},
                        NULL, &allocation));
    VK(vkBindBufferMemory(d, buf, allocation, 0));
    VkCommandPool pool;
    VK(vkCreateCommandPool(
        d,
        &(VkCommandPoolCreateInfo){.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
                                   .queueFamilyIndex = index},
        NULL, &pool));
    VkCommandBuffer cmd;
    VK(vkAllocateCommandBuffers(
        d,
        &(VkCommandBufferAllocateInfo){.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
                                       .commandPool = pool,
                                       .commandBufferCount = 1},
        &cmd));
    VK(vkBeginCommandBuffer(
        cmd, &(VkCommandBufferBeginInfo){.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO}));
    vkCmdFillBuffer(cmd, buf, 0, VK_WHOLE_SIZE, 0x733a);
    VkMemoryBarrier barrier = {.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER,
                               .srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT,
                               .dstAccessMask = VK_ACCESS_HOST_READ_BIT};
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &barrier,
                         0, NULL, 0, NULL);
    VK(vkEndCommandBuffer(cmd));
    VK(vkQueueSubmit(q, 1,
                     &(VkSubmitInfo){.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
                                     .commandBufferCount = 1,
                                     .pCommandBuffers = &cmd},
                     VK_NULL_HANDLE));
    VK(vkQueueWaitIdle(q));
    void *data;
    VK(vkMapMemory(d, allocation, 0, VK_WHOLE_SIZE, 0, &data));
    for (int i = 0; i < (1 << 18); i++)
        if (((uint32_t *)data)[i] != 0x733a)
            exit(7);
    printf("Vulkan %s queue=%d transfer readback 1 MiB OK\n", props.deviceName, index);
    vkUnmapMemory(d, allocation);
    vkDestroyCommandPool(d, pool, NULL);
    vkDestroyBuffer(d, buf, NULL);
    vkFreeMemory(d, allocation, NULL);
    vkDestroyDevice(d, NULL);
    vkDestroyInstance(inst, NULL);
}
int main(void) {
    vk_test();
    gl_test();
}
