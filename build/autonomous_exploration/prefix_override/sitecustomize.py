import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/ian-gabriel/Turtlebot_projects/install/autonomous_exploration'
