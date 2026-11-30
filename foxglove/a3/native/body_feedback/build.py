from pathlib import Path
import shlex,subprocess
proj=Path('/work/src/a3/a3_deploy_onnx_ref')
build=Path('/work/build/a3_pkg_rockchip/src/a3/a3_deploy_onnx_ref')
dirs=build/'CMakeFiles'
def flags(target):
    result=[]
    for line in (dirs/(target+'.dir/flags.make')).read_text().splitlines():
        if ' = ' in line:
            result+=shlex.split(line.split(' = ',1)[1])
    return result
cxx='aarch64-linux-gnu-g++'
compile_flags=flags('a3_body_drive_debug_record')+flags('a3_body_drive_debug_ros2_ts')
subprocess.run([cxx,*compile_flags,'-I/usr/include/eigen3','-I'+str(proj/'include'),'-c','/job/feedback.cpp','-o','/job/feedback.o'],check=True)
subprocess.run([cxx,'-std=c++20','-O2','-I/usr/include/eigen3','-I'+str(proj/'include'),'-c',str(proj/'src/robot_io/layouts.cpp'),'-o','/job/layouts.o'],check=True)
subprocess.run([cxx,'-std=c++20','-O2','-I/usr/include/eigen3','-I'+str(proj/'include'),'-c',str(proj/'src/robot_io/a3_layout_extra.cpp'),'-o','/job/extra.o'],check=True)
def link(target):
    return shlex.split((dirs/(target+'.dir/link.txt')).read_text())
linker=link('a3_body_drive_debug_record')
linker[4:7]=['/job/feedback.o','/job/layouts.o','/job/extra.o','-o','/job/hope_body_feedback']
linker.extend(x for x in link('a3_body_drive_debug_ros2_ts') if x.endswith('/libjsoncpp.a') or x.startswith(('joint_msgs_build/lib','/opt/ros/jazzy/lib/','-Wl,-rpath-link,')))
linker+=['-L/opt/ros/jazzy/lib','-lrclcpp','-lrcl','-lrmw','-lrcutils','-lrosidl_typesupport_introspection_cpp']
subprocess.run(linker,cwd=build,check=True)
