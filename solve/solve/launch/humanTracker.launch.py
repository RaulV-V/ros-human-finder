from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Launch humanTracker node with optimized detection parameters."""
    
    ld = LaunchDescription()
    
    # HumanTracker node
    human_tracker_node = Node(
        package='solve',
        executable='humanTracker',
        name='human_tracker',
        output='screen',
        parameters=[
            {'scan_topic': '/scan'},
            {'costmap_topic': '/map'},
            # Human position targets (adjust based on your scenario)
            {'human1_x': 1.11},
            {'human1_y': -0.91},
            {'human2_x': -12.11},
            {'human2_y': 15.19},
        ]
    )
    
    ld.add_action(human_tracker_node)
    return ld
