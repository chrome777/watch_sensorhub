
def bin_to_h_array(bin_file_path, h_file_path, array_name):
    # 读取二进制文件
    with open(bin_file_path, 'rb') as bin_file:
        binary_data = bin_file.read()

    # 将二进制数据转换为字节数组
    byte_array = bytearray(binary_data)

    # 初始化C风格的数组字符串
    array_str = f'const unsigned char {array_name}[] = {{\n'

    # 将字节数组转换为C风格的数组
    for byte in byte_array:
        array_str += f'    0x{byte:02X},\n'

    # 添加数组结束符
    array_str += '};\n'

    # 将C风格的数组字符串写入头文件
    with open(h_file_path, 'w') as h_file:
        h_file.write(array_str)
if __name__ == '__main__':
    # 使用函数
    bin_to_h_array("input.bin", "sensor_raw_output.h", "sensor_raw_data")

