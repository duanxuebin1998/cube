"""将现有电脑模拟器打包为独立 Windows EXE；构建产物只写入仓库 tmp。"""
import argparse
from importlib import metadata
import os
from pathlib import Path
import sys
import zipfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', required=True, type=Path)
    parser.add_argument('--run-dir', required=True, type=Path)
    parser.add_argument('--deps', required=True, type=Path)
    args = parser.parse_args()
    source = Path(__file__).resolve().parent
    output = args.run_dir.resolve()
    if not output.is_relative_to(source.parents[3] / 'tmp'):
        parser.error('--run-dir 必须在仓库 tmp 的任务目录内')
    library = args.library.resolve(strict=True)
    deps = args.deps.resolve(strict=True)
    work = output / 'build'
    release = output / 'release'
    for path in (work, release):
        path.mkdir(parents=True, exist_ok=True)
    os.environ['PYINSTALLER_CONFIG_DIR'] = str(work / 'pyinstaller-cache')
    sys.path[:0] = [str(source), str(deps)]
    import PyInstaller.__main__
    from simulator import APP_VERSION
    version_file = work / 'version-info.txt'
    version_tuple = tuple(int(part) for part in APP_VERSION.split('.')) + (0,)
    app_name = 'DM4传感器模拟器'
    version_file.write_text(f'''VSVersionInfo(
  ffi=FixedFileInfo(filevers={version_tuple}, prodvers={version_tuple}, mask=0x3f,
                   flags=0x0, OS=0x40004, fileType=0x1, subtype=0x0, date=(0,0)),
  kids=[StringFileInfo([StringTable('080404b0', [
      StringStruct('FileDescription', '{app_name}'),
      StringStruct('FileVersion', '{APP_VERSION}'),
      StringStruct('ProductName', 'CUBE DM4 Sensor Simulator'),
      StringStruct('ProductVersion', '{APP_VERSION}')])]),
      VarFileInfo([VarStruct('Translation', [2052, 1200])])])
''', encoding='utf-8')
    PyInstaller.__main__.run([
        '--onefile', '--windowed', '--noupx', '--noconfirm',
        '--name', app_name,
        '--distpath', str(release), '--workpath', str(work / 'pyinstaller'),
        '--specpath', str(work), '--paths', str(deps),
        '--add-binary', str(library) + os.pathsep + '.',
        '--version-file', str(version_file), str(source / 'simulator.py'),
    ])
    guide = release / '使用说明.txt'
    guide.write_text(f'''DM4 传感器模拟器 {APP_VERSION}（Windows 64 位免安装版）

双击“{app_name}.exe”即可打开，无需安装 Python、CMake 或编译器。
软件启动不自动打开串口。可以把整个压缩包解压到其它电脑使用。

1. 用自动收发方向的 USB 转 RS485 连接 CPU2 的传感器接口。
   接口为 RS485 A/B，不能直接连接 MCU 引脚。适配器驱动按设备说明安装。
2. 选择 COM 口，串口固定 9600 / 8N1。
3. 默认自动识别普通 DM4 与 SensorSafe，也可手动选择其中一种。
   普通 DM4 地址默认为1。通信方式1为交互应答，0为72字节主动上报。
   若恢复上次主机写入，连接后以状态栏显示的实际地址/方式为准。
   将“恢复上次主机写入”设为0后重连，可使用面板的初始参数。
4. 安全协议在“SensorSafe”填写与 CPU2 测试配置一致的设备身份和摘要。
   示例默认值不是投运配置，也不会自动照抄 CPU2 发来的摘要。
5. 点击“连接”，普通协议响应R/W/D/S/L/C；安全协议等待HELLO、START。
6. 修改返回参数后点击“应用参数”，下一帧生效。
   普通参数0～160可单独覆盖：R04为整数Hz（可负数），float32可设NaN。
7. 窗口直接显示全部原始RX/TX，包括噪声和未识别字节，以及字节计数。
   可筛选RX/TX、搜索字节/文字、暂停显示和导出当前显示。
   暂停仅冻结屏幕，串口和文件记录继续；恢复后显示近期800条缓存。
   “清空显示”不删除文件。“数据目录”可查看完整会话日志。
8. 左侧参数、右侧日志可拖动分隔条调整；参数页内可滚动。
   输入有改动时显示待应用，串口线程确认后才显示已应用。
   离线应用仅表示下次连接使用；保存配置不代表已应用。

默认数据目录：%LOCALAPPDATA%\\CUBE\\SensorSafeSimulator
应用本身可以移动位置；配置和日志保存在上述用户目录，不放进 EXE 临时解包目录。
安全身份和协议选择需断开后修改。安全协议断开重连需要新的 HELLO。
普通W65～160保存到dm4-memory.json；修改只作用于软件传感器。

支持频率、电容、温度、密度、黏度、电压、角度、磁零点、质量等参数，
以及 CRC 错误、低质量、暂停回报、完全掉线和额外数据年龄。
普通协议：2026-10-24新版 DM4 V4.0，8字节交互、72字节主动帧。
安全协议：SensorSafe V2 / DM4 Profile 2 / 界位测水功能 0x02，92字节帧。
自动模式不同时发送两种主动流；安全流运行期间须先STOP才能切回普通请求。
普通D/S直接切至模拟的扫频完成/自激状态，不模拟真实机械或扫频耗时。
温度/密度/黏度新数据位按模拟周期产生，读取R02后清除。
未设置的原始、标定及预留参数初值为0，不代表真实DM4标定数据。
TX表示字节已提交给串口驱动，不证明CPU2已接受。低质量故障只用于安全协议。
CPU2现有准入及投运配置要求保持原样。
电脑软件检查不能替代实际 USB 串口、CPU2、运动输出或设备安全确认。
''', encoding='utf-8-sig')
    notices = []
    for name in ('pyserial', 'pyinstaller'):
        package = metadata.distribution(name)
        notices.append(f'{name} {package.version}\n')
        for item in package.files or []:
            if Path(str(item)).name.upper().startswith(('LICENSE', 'COPYING')):
                path = package.locate_file(item)
                if path.is_file():
                    notices.append(path.read_text(encoding='utf-8', errors='replace'))
    python_license = Path(sys.base_prefix) / 'LICENSE.txt'
    if python_license.is_file():
        notices.extend(['Python / Tcl / Tk\n', python_license.read_text(encoding='utf-8', errors='replace')])
    (release / '第三方许可.txt').write_text('\n\n'.join(notices), encoding='utf-8-sig')
    archive = output / f'DM4SensorSimulator-{APP_VERSION}-win64.zip'
    with zipfile.ZipFile(archive, 'w', zipfile.ZIP_DEFLATED) as bundle:
        for path in sorted(release.iterdir()):
            if path.is_file():
                bundle.write(path, path.name)
    print(f'PACKAGE_EXIT=0\nEXE={release / (app_name + ".exe")}\nZIP={archive}')


if __name__ == '__main__':
    main()
