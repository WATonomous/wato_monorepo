# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
from setuptools import setup
import os
from glob import glob

package_name = "depth_estimation"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (
            os.path.join("share", package_name, "launch", "include"),
            glob("launch/include/*.launch.py"),
        ),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "torch", "open3d", "opencv-python"],
    zip_safe=True,
    maintainer="Parasmai",
    maintainer_email="pconjeevaram@watonomous.ca",
    description="TODO(wato): Package description",
    license="Apache 2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "depth_estimation_node = depth_estimation.depth_estimation:main"
        ],
    },
)
