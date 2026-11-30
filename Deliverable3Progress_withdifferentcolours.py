#!/usr/bin/env python3
import rclpy
import numpy as np
from rclpy.node import Node
from std_msgs.msg import UInt32, Float64MultiArray 
from geometry_msgs.msg import TwistStamped 
import time 
import math
import statistics

class FinalProject(Node):
    def __init__(self):
        super().__init__('Final_Project')
        self.get_logger().info('Final Project node has been initialized.')

        # --- LINE FOLLOWING PARAMETERS ---
        
        # might need to tune these values 
        # dead band
        self.dead_band = 7 # pixels
        # p
        self.kp = 0.0015
        # i
        # self.ki = 0.0000085
        self.integral = 0.0 # m/s
        # d
        self.kd = 0.0000085 # 0.000008
        self.derivative = 0.0
        self.lasterror = 0.0

        # target line index (pixels)
        self.desired = 320 # measured 330
        # initial speeds
        self.linear_speed = 0.03
        self.angular_speed = 0.03
        self.forward_duration = 1.0 / self.linear_speed
        self.angular_duration = 90 / (math.degrees(self.angular_speed))
        self.integral_limit = 5000.0

        self.cmd_pub = self.create_publisher(TwistStamped, "cmd_vel", 10)

        # --- LOCALIZATION ---

        self.state_model = [[0.85, 0.05, 0.05], # row 1 = X - chi
               [0.1, 0.9, 0.1], 
               [0.05, 0.05, 0.85]]

        # cols: blue green yellow orange
        self.measurement_model = [[0.6, 0.2, 0.05, 0.05], # row 1 = blue
                            [0.2, 0.6, 0.05, 0.05], 
                            [0.05, 0.05, 0.65, 0.2], 
                            [0.05, 0.05, 0.15, 0.6], 
                            [0.1, 0.1, 0.1, 0.1]]

        # --- OFFICES ---
        self.targets = [5, 10, 11] # will be given

        self.zk_list = ["white"]*40
        self.counter = 0

        self.zk = None
        self.z2k = None
        self.U = 1
        self.k = 0

        self.beliefs = self.initialize_belief()

        # --- SUBSCRIBERS ---

        # line_idx for line-following
        self.color_sub = self.create_subscription(
            UInt32, "line_idx", self.camera_callback, 1
        )
        
        # mean RGB of the image for localization
        self.rgb_sub = self.create_subscription(
            Float64MultiArray, "mean_img_rgb", self.rgb_callback, 1
        )
        # latest RGB reading (None until first message)
        self.mean_rgb = [0.0, 0.0, 0.0]

        # fixed mean-rgb values based on colours.py 
        # turn auto white balance off before every run via ros2 param set /v4l2_camera 'white_balance_auto_&_preset'
        # for afternoon in the lab with daylight:
        self.ref_normal = {"white": [120, 102, 95], "blue": [136, 134, 128], "green": [155, 140, 80],
                           "yellow": [175, 126, 47], "orange": [190, 79, 57]}
        # for night in the lab without daylight:
        self.ref_night = {"white": [140, 112, 95], "blue": [183, 174, 165], "green": [199, 182, 102],
                          "yellow": [225, 166, 60], "orange": [241, 120, 84]}


        self.ref_rgb = self.ref_night
        self.use_reference_colours = True

        # --- MOVEMENT ---
        self.state_elapsed = 0
        self.period = 1.0 / 10

    def colors(self, rgb):
        """Convert mean RGB to a color name and check colours"""
        r, g, b = rgb
        
        if self.use_reference_colours:
            best = "white"
            best_d = None
            for name, ref in self.ref_rgb.items():
                d = (r - ref[0])**2 + (g - ref[1])**2 + (b - ref[2])**2
                if best_d is None or d < best_d:
                    best = name
                    best_d = d
            self.get_logger().info("COLOUR (nearest reference): " + best)
            return best

        mag = float(r + g + b)  # see if normalizing yields better results
        norm_r = 0
        norm_g = 0
        norm_b = 0
        if mag != 0:
            norm_r = r / mag
            norm_g = g / mag
            norm_b = b / mag
        
        self.get_logger().info("\n\nNORMS (in colors): ")
        self.get_logger().info(str(norm_r))
        self.get_logger().info(str(norm_g))
        self.get_logger().info(str(norm_b))
        
        self.get_logger().info("COLOUR (in colors):")

        ## elif r > 160 and norm_b < 0.2:
        # if norm_r > 0.4 and norm_b < 0.2:
        if r > 230 and g > 120 and b > 90:
            # elif norm_r > 0.4 and norm_b < 0.2:
            # r is really large
            self.get_logger().info("orange")
            return "orange"
        elif r < 160 or g < 150 or b < 150: #abs(norm_g - norm_b) < 0.01:
            # g and b even, r higher
            self.get_logger().info("white")
            return "white"
        elif abs(norm_r - norm_g) < 0.01 and abs(norm_b - norm_g) < 0.01:
            # all kind of even
            self.get_logger().info("blue")
            return "blue"
        elif abs(norm_r - norm_g) < 0.02 or abs(norm_r - norm_b) < 0.02:
            # r and b even, g higher
            self.get_logger().info("green")
            return "green"
        elif norm_r > 0.36:
            # r stil kind of large
            self.get_logger().info("yellow")
            return "yellow"
        else: 
            self.get_logger().info("white 2")
            return "white"

    # --- CALLBACKS ---

    def rgb_callback(self, msg):
        """Callback to store the latest mean RGB"""
        # maybe convert it to a int or string representing each color
        self.mean_rgb = list(msg.data)

    def camera_callback(self, msg):
        """Callback for line index."""
        # access the line_idx using msg.data

        self.get_logger().info("\ncamera callback")

        # some line following stuff we may or may not use
        actual = msg.data
        error = self.desired - actual 

        # update next color reading
        self.zk_list[self.counter] = self.colors(self.mean_rgb)
        mc = statistics.mode(self.zk_list) # main colour

        self.get_logger().info("listttttttttttttttttttttttttttt")
        self.get_logger().info(str(self.zk_list))
        # self.get_logger().info("should be orange")
        # self.get_logger().info(str(self.zk_list[self.counter]))

        self.get_logger().info("MCCCCCCCCCCCCCCCCCCCCC")
        self.get_logger().info(str(mc))

        # update counter
        if self.counter != 39:
            self.counter += 1
        else:
            self.counter = 0

        self.get_logger().info("\nmc (in camera_callback):")
        self.get_logger().info(mc)
        self.get_logger().info(str(self.counter))

        # we are not on white
        if mc != "white":
            u = 0.05
            # UNCOMMENT FOR DELIVERABLE 3
            
            #if statistics.mode(self.zk_list)
            if self.zk != mc:
            
                # self.k += 1
                self.zk = mc
                #self.straight_color(u)
                #if self.z2k == 'white':
                #    self.follow_the_line(error)
                
                self.beliefs = self.belief_update(self.correction(self.prediction(self.beliefs, self.U), self.zk))

                self.get_logger().info("beliefs after update (offices 2-12): " + str([round(b, 3) for b in self.beliefs]))

                if max(self.beliefs)>0.5:
                    if (self.beliefs.index(max(self.beliefs)) + 2) in self.targets: # maybe +2 or +0
                        self.get_logger().info("OFFICE STOP YAYYYYYYYYYYYYYYY:")
                        # UNCOMMENT FOR DELIVERABLE 4
                        # self.turn()

            # implement the mode based prediction / one final decision on the colour per single piece of paper
            
            self.straight(u)

            self.get_logger().info("\nCOLOUR:")
            self.get_logger().info(mc)
            # self.get_logger().info("colour idx:")
            # self.get_logger().info(str(self.mean_rgb))
            self.get_logger().info("beliefs:")
            self.get_logger().info(str(self.zk))
            # maximumbelief = self.beliefs[0]
            # i = 0
            # while i < 11:
            #     if maximumbelief == max(self.beliefs[i]):
            #         i+=1
            # maxcolour = i
            # self.get_logger().info("maxcolour")
            # self.get_logger().info(maxcolour)

            self.get_logger().info("\n\n")
            self.get_logger().info(str(max(self.beliefs)))
            self.get_logger().info(str(self.beliefs.index(max(self.beliefs))+2))
            self.get_logger().info("\n\n")


        else:
            # forget the last colour once back on white to avoid issues with the double orange situation
            self.zk = None
            self.follow_the_line(error)

        # beliefs
        # self.get_logger().info(str(self.beliefs))

    # Straight
    def straight(self, u):
        twist_stamped = TwistStamped()
        twist_stamped.twist.angular.z = 0.0
        twist_stamped.twist.linear.x = u
        twist_stamped.header.stamp = self.get_clock().now().to_msg()
        self.cmd_pub.publish(twist_stamped)

    # Straight + color
    def straight_color(self, u):
        counter = 0
        twist_stamped = TwistStamped()
        #start_time = self.state_elapsed
        #while self.state_elapsed - start_time < 3.0:
        while counter < 1000:
            twist_stamped.twist.angular.z = 0.0
            twist_stamped.twist.linear.x = u
            self.cmd_pub.publish(twist_stamped)
            counter += 1
        # self.checkpoint += 1
        self.z2k = self.colors(self.mean_rgb)
 
      
    # Turning
    def turn(self):
        twist_stamped = TwistStamped()
        start_time = time.time()
        
        while self.state_elapsed < self.angular_duration:  # "turn"
            twist_stamped.twist.linear.x = 0.0
            twist_stamped.twist.angular.z = self.angular_speed
            self.cmd_pub.publish(twist_stamped)
            self.state_elapsed += self.period
        # while self._state_elapsed < 2*self.angular_duration:  # "turn"
        #     twist_stamped.twist.linear.x = 0.0
        #     twist_stamped.twist.angular.z = - self.angular_speed
        #     self.cmd_pub.publish(twist_stamped)

        while self.state_elapsed < self.forward_duration + self.angular_duration:  # "turn"
            twist_stamped.twist.linear.x = 0.0
            twist_stamped.twist.angular.z = - self.angular_speed
            self.cmd_pub.publish(twist_stamped)
            self.state_elapsed += self.period
        self.get_logger().info("AHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHH TURNINGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGG")

    # --- LINE FOLLOWING ---

    def follow_the_line(self, error): 
        twist_stamped = TwistStamped()
        # timestamp for the stamped message
        twist_stamped.header.stamp = self.get_clock().now().to_msg()

        # # integral
        # self.integral = self.integral + error
        # # anti-windup clamp
        # self.integral = max(-self.integral_limit, min(self.integral_limit, self.integral))

        # derivative
        self.derivative = error - self.lasterror
        self.lasterror = error

        # pid
        correction = self.kp*error + self.kd*self.derivative # + self.ki*self.integral

        self.get_logger().info(str(error))
        self.get_logger().info(str(correction))


        # correction
        if error > self.dead_band/2: # landmark left of robot
            self.angular_speed = correction
            #self.linear_speed = 0.01
            twist_stamped.twist.angular.z = self.angular_speed
            twist_stamped.twist.linear.x = self.linear_speed
            self.get_logger().info("case 1, landmark on left")

        elif error < -self.dead_band/2: # landmark right of robot
            self.angular_speed = correction
            #self.linear_speed = 0.01
            twist_stamped.twist.angular.z = self.angular_speed
            twist_stamped.twist.linear.x = self.linear_speed
            self.get_logger().info("case 2, landmark on right")

        else:
            self.angular_speed = 0.0
            self.linear_speed = 0.03
            twist_stamped.twist.angular.z = self.angular_speed
            twist_stamped.twist.linear.x = self.linear_speed
            self.get_logger().info("case 3")

        # drive
        
        self.cmd_pub.publish(twist_stamped)

    # --- LOCALIZATION ---

    # this one might be unecessary, a simple check directly in camera_callback might be enough
    # def should_localize(self):
    #     """Return True if a bayesian localization step is needed."""
    #     if self.mean_rgb is None:
    #         return False
    #     # TODO: e.g. check if the RGB matches a colour marker
    #     return False


    # --- BAYESIAN LOCALIZATION ---

    
    def initialize_belief(self):
        belief = [1/11, 1/11, 1/11, 1/11, 1/11, 1/11, 1/11, 1/11, 1/11, 1/11, 1/11]
        return belief

    def prediction(self, belief, u):
        belief_pred = [0] * len(belief)
        for i in range(len(belief)):
            if u == -1:
                belief_pred[i] = self.state_model[2][0] * belief[(i-1)%11] + self.state_model[1][0] * belief[i] + self.state_model[0][0] * belief[(i+1)%11]
            elif u == 0:
                belief_pred[i] = self.state_model[0][1] * belief[(i+1)%11] + self.state_model[1][1] * belief[i] + self.state_model[2][1] * belief[(i-1)%11]
            else:
                belief_pred[i] = self.state_model[0][2] * belief[(i+1)%11] + self.state_model[1][2] * belief[i] + self.state_model[2][2] * belief[(i-1)%11]
        return belief_pred  

    def correction(self, belief_pred, z):
        belief_corr = [0] * len(belief_pred)
        for i in range(len(belief_corr)):
            if i == 0 or i == 8:
                a  = 2
            elif i == 1 or i== 5 or i == 9:
                a = 1
            elif i == 2 or i == 6 or i == 10:
                a = 0
            elif i == 3 or i == 4 or i == 7: 
                a = 3
            if z == "blue":
                belief_corr[i] = self.measurement_model[0][a] * belief_pred[i]
            elif z == "green":
                belief_corr[i] = self.measurement_model[1][a] * belief_pred[i]
            elif z == "yellow":
                belief_corr[i] = self.measurement_model[2][a] * belief_pred[i]
            elif z == "orange":
                belief_corr[i] = self.measurement_model[3][a] * belief_pred[i]
            else:
                belief_corr[i] = self.measurement_model[4][a] * belief_pred[i]
        return belief_corr

    def belief_update(self, belief_corr):
        total= 0
        for e in belief_corr:
            total += e
        for i in range(len(belief_corr)):
            belief_corr[i] = belief_corr[i] / total
        belief_update = belief_corr
        return belief_update



def main():
    rclpy.init()
    node = FinalProject()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.destroy_node()

if __name__ == '__main__':
    main()