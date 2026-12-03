#constantly sends data to vision node on the coordinates of different features we are searching for
#possible uses HSV to determine what is a lincoln log and what is not, and maybe
#an april tag in the middle of the lincoln log structure to determine where to put the logs
#subscribes to : camera topic

import rclpy
from time import sleep
from std_msgs.msg import String
import math

class vision_node(Node):
    #create list of logs in and out of structure
    pass 

class log():
    def __init__(self, p1, p2, vec):
        self.p1 = p1
        self.p2 = p2
        self.vec = vec


def main():
    print('Hi from vision_node')


if __name__ == '__main__':
    main()
