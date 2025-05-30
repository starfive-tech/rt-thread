#include <rtthread.h>
#include <rtdevice.h>
#include <dfs_fs.h>
#include <dfs_ramfs.h>

static int mount_sdcard(void)
{
	static char ramfs_buf[512 * 1024];  // static alloc 512 kB memory
	struct dfs_ramfs *tmpfs = dfs_ramfs_create(ramfs_buf, sizeof(ramfs_buf));

	if (dfs_mount(RT_NULL, "/", "ram", 0, tmpfs) == 0) {
		rt_kprintf("[RAMFS] Mounted to root successfully!\n");
		rt_thread_delay(50);

/*
        if (mkdir("/sdcard", 0777) == 0) {
            rt_kprintf("Created /sdcard directory\n");
        } else {
            rt_kprintf("Failed to create /sdcard: %d\n", rt_get_errno());
        }
*/

		dfs_unmount("/");
		rt_thread_mdelay(100);

		if (dfs_mount("SDIO1", "/", "elm", 0, 0) == 0) {
			rt_kprintf("[SD] File system mounted to root directory.\n");
		} else {
			rt_kprintf("failed to mount SD card!\n");
		}
		return 0;
	}

	rt_kprintf("[RAMFS] Mount failed!\n");

	return -1;
}

MSH_CMD_EXPORT(mount_sdcard, Mount SDCard to root directory);
