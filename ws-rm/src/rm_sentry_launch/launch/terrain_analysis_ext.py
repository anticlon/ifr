from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    checkTerrainConn = LaunchConfiguration('checkTerrainConn')

    return LaunchDescription([

        DeclareLaunchArgument(
            'checkTerrainConn',
            default_value='false'
        ),

        Node(
            package='terrain_analysis_ext',
            executable='terrainAnalysisExt',
            name='terrainAnalysisExt',
            output='screen',

            parameters=[{
                'scanVoxelSize': 0.1,
                'decayTime': 0.2,
                'noDecayDis': 0.0,
                'clearingDis': 20.0,
                'useSorting': True,
                'quantileZ': 0.2,
                'vehicleHeight': 1.0,
                'voxelPointUpdateThre': 100,
                'voxelTimeUpdateThre': 2.0,
                'lowerBoundZ': -1.5,
                'upperBoundZ': 0.5,
                'disRatioZ': 0.2,
                'checkTerrainConn': False,
                'terrainConnThre': 0.5,
                'terrainUnderVehicle': -0.75,
                'ceilingFilteringThre': 2.0,
                'localTerrainMapRadius': 4.0
            }]
        )
    ])