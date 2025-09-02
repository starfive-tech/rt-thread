# SOEM编译错误修复说明

## 修复的问题

### 1. ethercat.c文件中的eth_device错误

**文件**: `bsp/starfive/libraries/SOEM_1.4.0/soem/ethercat.c`

**问题**: 第348行使用了未定义的`struct eth_device`类型
```c
// 修复前
struct eth_device* gmac = (struct eth_device*)&dw_gmac[0].eth;
if (!gmac->link_status)

// 修复后  
gmac_handle_t* gmac = &dw_gmac[0];
if (!gmac->phy_dev || !gmac->phy_dev->link_status)
```

**原因**: 由于我们修改了GMAC驱动，将`eth_device`改为了`rt_device`，但SOEM代码中仍然在使用旧的类型。

### 2. ETH.c文件中的eth_device错误

**文件**: `bsp/starfive/libraries/SOEM_1.4.0/oshw/ETH.c`

**问题**: 使用了未定义的`struct eth_device`类型和lwip的pbuf结构

**修复内容**:
- 移除了lwip相关的头文件包含
- 将`struct eth_device*`改为`rt_device_t`
- 将`gmac->eth_rx()`和`gmac->eth_tx()`改为`rt_device_read()`和`rt_device_write()`
- 移除了pbuf相关的数据结构

## 检查结果

经过全面检查，SOEM文件夹中的其他文件都没有类似的问题：

### soem文件夹
- ✅ 无eth_device相关代码
- ✅ 无lwip相关代码
- ✅ 无pbuf相关代码

### osal文件夹  
- ✅ 无eth_device相关代码
- ✅ 无lwip相关代码
- ✅ 无pbuf相关代码

### oshw文件夹
- ✅ ETH.c已修复
- ✅ nicdrv.c使用正确的eth_recv_ect_frame函数
- ✅ 其他文件无问题

## 修复后的功能

1. **SOEM库可以正常编译**
2. **保持了原有的EtherCAT功能**
3. **适配了新的GMAC驱动接口**
4. **移除了lwip依赖**

## 使用说明

修复后，SOEM库可以正常使用：

```c
// 初始化EtherCAT
open_ethercat_soem();

// 发送EtherCAT帧
eth_send_ect_frame(tx_data, len);

// 接收EtherCAT帧  
int len = eth_recv_ect_frame(rx_data);
```

## 注意事项

1. 确保GMAC驱动已正确初始化
2. 确保网络链路已建立
3. 使用前需要调用`rt_hw_gmac_init()`
