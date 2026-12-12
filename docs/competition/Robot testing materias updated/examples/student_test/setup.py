from setuptools import setup
setup(name='student_test', version='0.1.0', packages=['student_test'], data_files=[('share/ament_index/resource_index/packages',['resource/student_test']),('share/student_test',['package.xml'])], entry_points={'console_scripts':['odom_node = student_test.odom_node:main']})
