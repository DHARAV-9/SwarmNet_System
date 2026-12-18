from setuptools import setup

package_name = "swarmnet_master"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    package_data={
        package_name: ["static/leaflet/*", "static/leaflet/images/*", "fixtures/*.json"],
    },
    include_package_data=True,
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (
            f"share/{package_name}/launch",
            ["launch/swarm_grid.launch.py", "launch/mavros_fleet.launch.py"],
        ),
        (
            f"share/{package_name}/static/leaflet",
            [
                "swarmnet_master/static/leaflet/leaflet.css",
                "swarmnet_master/static/leaflet/leaflet.js",
                "swarmnet_master/static/leaflet/LICENSE",
                (
            f"share/{package_name}/fixtures",
            ["swarmnet_master/fixtures/osm_zurich_buildings_fixture.json"],
        ),
    ],
        ),
        (
            f"share/{package_name}/static/leaflet/images",
            [
                "swarmnet_master/static/leaflet/images/layers.png",
                "swarmnet_master/static/leaflet/images/layers-2x.png",
                "swarmnet_master/static/leaflet/images/marker-icon.png",
                "swarmnet_master/static/leaflet/images/marker-icon-2x.png",
                "swarmnet_master/static/leaflet/images/marker-shadow.png",
                (
            f"share/{package_name}/fixtures",
            ["swarmnet_master/fixtures/osm_zurich_buildings_fixture.json"],
        ),
    ],
        ),
        (
            f"share/{package_name}/fixtures",
            ["swarmnet_master/fixtures/osm_zurich_buildings_fixture.json"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    entry_points={
        "console_scripts": [
            "master_node = swarmnet_master.master_node:main",
            "map_ui_node = swarmnet_master.map_ui_node:main",
            "camera_bridge_node = swarmnet_master.camera_bridge_node:main",
        ]
    },
)
