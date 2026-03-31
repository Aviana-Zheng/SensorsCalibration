#!/bin/bash

EXEC_FILE="./bin/run_distortion_measure"

# 遍历101到120的数字
for i in {101..120}; do
  # 定义图片路径
    IMG_PATH="data/${i}.png"
    
    # 检查图片文件是否存在（可选，根据需求决定是否保留）
    if [ ! -f "$IMG_PATH" ]; then
        echo "警告: 图片文件 $IMG_PATH 不存在，跳过..."
        continue
    fi

    # 执行测量命令
    echo "正在处理: $IMG_PATH"
    "$EXEC_FILE" "$IMG_PATH"
    
    # 检查命令执行结果
    if [ $? -eq 0 ]; then
        echo "成功处理: $IMG_PATH"
    else
        echo "错误: 处理 $IMG_PATH 时失败！"
    fi

    # 定义图片路径
    IMG_PATH="data/${i}_dis.png"
    
    # 检查图片文件是否存在（可选，根据需求决定是否保留）
    if [ ! -f "$IMG_PATH" ]; then
        echo "警告: 图片文件 $IMG_PATH 不存在，跳过..."
        continue
    fi

    # 执行测量命令
    echo "正在处理: $IMG_PATH"
    "$EXEC_FILE" "$IMG_PATH"
    
    # 检查命令执行结果
    if [ $? -eq 0 ]; then
        echo "成功处理: $IMG_PATH"
    else
        echo "错误: 处理 $IMG_PATH 时失败！"
    fi
    
done

echo "所有文件处理完成！"
exit 0