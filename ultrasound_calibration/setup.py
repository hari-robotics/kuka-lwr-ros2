from setuptools import setup

package_name = "ultrasound_calibration"

# Python sources in scripts/, installed as the module ultrasound_calibration (import ultrasound_calibration.<script>).
# config/ is not installed: the calibration writes its results to the config/ of the source package, the single copy
# read by every user (probe_calibration.CONFIG_DIR finds it from the source or the install space)
setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    package_dir={package_name: "scripts"},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="hari",
    maintainer_email="hari@todo.todo",
    description="Calibration of the ultrasound image frame with respect to the end effector",
    license="TODO",
    entry_points={
        "console_scripts": [
            "record_landmark = ultrasound_calibration.record_landmark:main",
            "us_image_frame_calibration = ultrasound_calibration.us_image_frame_calibration:main",
            "us_image_frame_validation = ultrasound_calibration.us_image_frame_validation:main",
            "probe_interface = ultrasound_calibration.probe_interface:main",
        ],
    },
)
