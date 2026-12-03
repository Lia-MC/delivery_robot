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
        self.kp = 0.0020
        # i
        # self.ki = 0.000008
        self.integral = 0.0 # m/s
        # d
        self.kd = 0.00001 # 0.000008
        self.derivative = 0.0
        self.lasterror = 0.0

        # target line index (pixels)
        self.desired = 320 # measured 330
        # initial speeds
        self.linear_speed = 0.005
        self.angular_speed = 0.01
        self.forward_duration = 1.0 / self.linear_speed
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
        self.targets = [5, 8, 10] # will be given
        self.targetcount = 0

        self.zkls = 20
        self.zk_list = ["white"]*self.zkls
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

        # --- MOVEMENT ---
        self.state_elapsed = 0
        self.period = 1.0 / 10
        self.L = []
        #self.done = 0

        # turning at offices
        # turn 90
        self.doturn = 0
        self.dotheturn = 0
        self.turn_speed = 0.1
        self.angular_duration = 100 / (math.degrees(self.turn_speed))
        self.ang_elapsed = 0

        # --- DEBUGGING ---
        self.allstates = ["white"]

    def colors(self, rgb):
        """Convert mean RGB to a color name and check colours"""
        r, g, b = rgb

        mag = float(r + g + b)  # see if normalizing yields better results
        norm_r = 0
        norm_g = 0
        norm_b = 0
        if mag != 0:
            norm_r = r / mag
            norm_g = g / mag
            norm_b = b / mag
        
        self.get_logger().info("\n\nNORMS (in colors): ")
        # self.get_logger().info(str(norm_r))
        # self.get_logger().info(str(norm_g))
        # self.get_logger().info(str(norm_b))
        
        self.get_logger().info("COLOUR (in colors):")
        self.get_logger().info("red: " + str(r))
        self.get_logger().info("green: " + str(g))
        self.get_logger().info("blue: " + str(b))

        ## elif r > 160 and norm_b < 0.2:
        # if norm_r > 0.4 and norm_b < 0.2:

        if r > 230 and g > 115 and b < 110:
        # close to the limit for blue and green 
            # elif norm_r > 0.4 and norm_b < 0.2:
            # was b > 85
            # r is really large
            self.get_logger().info("orange")
            return "orange"
        #elif r < 155 or g < 145 or b < 145: #abs(norm_g - norm_b) < 0.01:
        elif g > 170 and r < g and b < g and abs(norm_r - norm_b) < 0.035: #and abs(norm_b - norm_g) > 0.015:
        # was r > b maybe change to norm r - norm b < 0.02
        # potentially also check b < g
        # elif abs(norm_r - norm_g) < 0.02 or abs(norm_r - norm_b) < 0.02 and b < 190:
        # elif abs(norm_r - norm_g) < 0.02 or abs(norm_r - norm_b) < 0.02:
            # r and b even, g higher
            self.get_logger().info("green")
            return "green"
        #elif b > r and b > g: #and abs(norm_r-norm_g) < 0.015: #g > r and g > b:
        elif b > 170 and r > 190 and g < 170: #r > b and b > g and b > 170: #g > 160 and abs(norm_r - norm_g) < 0.015 and abs(norm_b - norm_g) < 0.015:
            # IS PURPLE
            # 217 156 and 198 AND 210 146 187
            # all kind of even
            # r kind of lower
            self.get_logger().info("blue")
            return "blue"
        elif r < 165 and g < 155 and b < 155:
        # close to the limit at blue
        # close to the limit for red
        # was 165 155 155
            # g and b even, r higher
            self.get_logger().info("white")
            return "white"
        elif r > g and g > b:
        # back to yellow
        # potentially check if red is big enough when checking yellow
        # red and green are kind of close sometimes
        # elif r > 180 and 180 < b: # norm_r > 0.33 and norm_g > 0.33 and norm_b > 0.32 
        # elif norm_r > 0.33 and norm_g > 0.33 and norm_b > 0.32:
            # r stil kind of large
            self.get_logger().info("yellow")
            return "yellow"
        else: 
            self.get_logger().info("white 2")
            return "white"

        # if r > 140 and g > 135  and b > 130: 
        #     self.get_logger().info("white2")
        #     return "white2"
        # elif r > 245:
        #     self.get_logger().info("orange")
        #     return "orange"
        # elif r > 185 and r < 200 and g > 185 and g < 200 and b > 185 and b < 200 :
        #     self.get_logger().info("blue")
        #     return "blue"
        # elif r > 195 and r < 210 and g > 185 and g < 200 and b > 115 and b < 155:
        #     self.get_logger().info("green")
        #     return "green"
        # elif r > 220 and r < 240 and g > 180 and g < 200 and b > 75 and b < 105:
        #     self.get_logger().info("yellow")
        #     return "yellow"

    # --- CALLBACKS ---

    def rgb_callback(self, msg):
        """Callback to store the latest mean RGB"""
        # maybe convert it to a int or string representing each color
        self.mean_rgb = list(msg.data)

    def camera_callback(self, msg):
        """Callback for line index."""
        # access the line_idx using msg.data
        self.get_logger().info("\ncamera callback")

        # LINE FOLLOWING STUFF
        actual = msg.data
        error = self.desired - actual 

        # NEXT COLOUR READING
        self.zk_list[self.counter] = self.colors(self.mean_rgb)
        mc = statistics.mode(self.zk_list) # main colour

        self.get_logger().info("listttttttttttttttttttttttttttt")
        self.get_logger().info(str(self.zk_list))
        # self.get_logger().info("should be orange")
        # self.get_logger().info(str(self.zk_list[self.counter]))

        self.get_logger().info("MCCCCCCCCCCCCCCCCCCCCC")
        self.get_logger().info(str(mc))

        # update counter
        if self.counter != self.zkls-1:
            self.counter += 1
        else:
            self.counter = 0

        self.get_logger().info("\n\nmc (in camera_callback):")
        self.get_logger().info(mc)
        self.get_logger().info(str(self.counter))

        # when colour changes to white or white changes to colour:
        #     forward for 1 sec 
        #     stop for 2 secs to get 40 sensing measureself.integral = self.integral + errorments
        #     get belief calculation 
        #     go straight until colour changes


        # WHAT TO DO WITH THE COLOUR
        if self.doturn == 1:
            self.turn()
        #elif mc == "white":
        # USE THE ABOVE LF WHEN NOT DEBUGGING
        elif mc == "white":
        # white: line follow
            self.zk = mc # now prev colour will be white
            if len(self.allstates) == 0:
                self.allstates.append("white")
            elif self.allstates[len(self.allstates)-1] != "white":
                self.allstates.append("white")
            self.get_logger().info("LINE FOLLWING (if mc == white)")
            self.follow_the_line(error)
            if self.dotheturn == 1:
                self.doturn = 1
        elif mc != self.zk and self.allstates[len(self.allstates)-1] == "white":
        # different colour than white but saw white just before, verify colour
            # self.straight(u, 1.0)
            self.zk = self.straightstop(0.05, 1.0)

            # do not update state while still going straight or stopping
            # ADDIGN THIS IF SCREWED SOMETHING UP
            if self.zk != "...":
                self.allstates.append(self.zk)
                self.get_logger().info("CHANGE IN COLOUR -------------------------")
                self.get_logger().info(str(self.allstates))

                if self.zk != 'white':
                    self.beliefs = self.belief_update(self.correction(self.prediction(self.beliefs, self.U), self.zk))
                    self.get_logger().info("beliefs after update (for offices 1-11): " + str([round(b, 3) for b in self.beliefs]))
                    if max(self.beliefs)>0.85:
                        if (self.beliefs.index(max(self.beliefs)) + 1) == self.targets[self.targetcount]: 
                            self.get_logger().info("OFFICE STOP YAYYYYYYYYYYYYYYY:")

                            # FOR DELIVERABLE 4, UNCOMMENT THIS
                            self.dotheturn = 1 
                            self.targetcount += 1
                            if self.targetcount == 2:
                                self.targetcount = 0
                
                    # move to next part
                    #self.straight(0.05, )
                # else:
                #     self.follow_the_line()
                elif self.zk == 'white':
                    self.get_logger().info("colour back to white????????? When would this happen?????")
                    # forget the last colour once back on white to avoid issues with the double orange situation
                    if self.dotheturn == 1:
                        self.doturn = 1
                    self.zk = None
                    self.follow_the_line(error)

                mc = self.zk
        # elif mc == "white":
        #     self.follow_the_line(error)
        else:
        # same colour as prev, go until it hits white
            self.straight(0.05)

        self.get_logger().info("END OF CAMERA CALLBACK!!!!!!!!!!!!")
        self.get_logger().info(str(self.allstates))
        self.get_logger().info("zk: " + str(self.zk))
        self.get_logger().info("current beliefs:" + str([round(b, 3) for b in self.beliefs]))


        # # we are not on white
        # if mc != "white":
        #     u = 0.05
        #     # UNCOMMENT FOR DELIVERABLE 3
            
        #     #if statistics.mode(self.zk_list)
        #     if self.zk != mc:
            
        #         # self.k += 1
        #         self.zk = mc
        #         #self.straight_color(u)
        #         #if self.z2k == 'white':
        #         #    self.follow_the_line(error)
                
        #         self.beliefs = self.belief_update(self.correction(self.prediction(self.beliefs, self.U), self.zk))

        #         self.get_logger().info("beliefs after update (for offices 2-12): " + str([round(b, 3) for b in self.beliefs]))

        #         if max(self.beliefs)>0.5:
        #             if (self.beliefs.index(max(self.beliefs)) + 2) in self.targets: 
                        
        #                 self.get_logger().info("OFFICE STOP YAYYYYYYYYYYYYYYY:")

        #                 # FOR DELIVERABLE 4, UNCOMMENT THIS
        #                 # self.turn() 

        #     # implement the mode based prediction / one final decision on the colour per single piece of paper
            
        #     self.straight(u)

        #     self.get_logger().info("\nCOLOUR:")
        #     self.get_logger().info(mc)
        #     # self.get_logger().info("colour idx:")
        #     # self.get_logger().info(str(self.mean_rgb))
        #     self.get_logger().info("beliefs:")
        #     self.get_logger().info(str(self.zk))
        #     # maximumbelief = self.beliefs[0]
        #     # i = 0CCCCCCCCCC
        #     # while i < 11:
        #     #     if maximumbelief == max(self.beliefs[i]):
        #     #         i+=1
        #     # maxcolour = i
        #     # self.get_logger().info("maxcolour")
        #     # self.get_logger().info(maxcolour)

        #     self.get_logger().info("\n\n")
        #     self.get_logger().info(str(max(self.beliefs)))
        #     self.get_logger().info(str(self.beliefs.index(max(self.beliefs))+2))
        #     self.get_logger().info("\n\n")

        
        # beliefs
        # self.get_logger().info(str(self.beliefs))

    # Straight
    def straight(self, u):#, time):
        twist_stamped = TwistStamped()
        twist_stamped.twist.angular.z = 0.0
        twist_stamped.twist.linear.x = u
        self.cmd_pub.publish(twist_stamped)

        # if we want to implement time
        # state_elapsed = 0.0
        # if state_elapsed < time:
        #     twist_stamped.twist.angular.z = 0.0
        #     twist_stamped.twist.linear.x = u
        #     twist_stamped.header.stamp = self.get_clock().now().to_msg()
        #     state_elapsed += 1.0 / 10.0
        #     self.cmd_pub.publish(twist_stamped)


    # Stop
    def straightstop(self, u, time):
        twist_stamped = TwistStamped()
        #state_elapsed = 0.0
        if self.state_elapsed < time:
            self.get_logger().info("going straight")
            twist_stamped.twist.angular.z = 0.0
            twist_stamped.twist.linear.x = u
            twist_stamped.header.stamp = self.get_clock().now().to_msg()
            self.cmd_pub.publish(twist_stamped)
        #state_elapsed = 0.0
        elif self.state_elapsed < 4 * time:
            self.get_logger().info("stopped:")
            self.get_logger().info(str(self.state_elapsed/(4*time)))
            twist_stamped.twist.angular.z = 0.0
            twist_stamped.twist.linear.x = 0.0
            twist_stamped.header.stamp = self.get_clock().now().to_msg()
            self.cmd_pub.publish(twist_stamped)
            self.L.append(self.colors( self.mean_rgb))
        else:
            self.get_logger().info("return mode")
            self.state_elapsed = 0.0
            mode = statistics.mode(self.L)
            self.L = []
            return mode

        # gets here when it is still going straight OR stopping
        self.state_elapsed += 1.0 / 10.0
        # MAKE IT SO DOES NOT KEEP STOPPING ON WHITE
        return "..."
        # else:
        #     self.get_logger().info("mode")
        #     self.zc=statistics.mode(self.L)
        #     if self.zc != 'white':
        #         self.beliefs = self.belief_update(self.correction(self.prediction(self.beliefs, self.U), self.zk))
        #         self.get_logger().info("beliefs after update (for offices 2-12): " + str([round(b, 3) for b in self.beliefs]))
        #         if max(self.beliefs)>0.5:
        #             if (self.beliefs.index(max(self.beliefs)) + 2) in self.targets: 
        #                 self.get_logger().info("OFFICE STOP YAYYYYYYYYYYYYYYY:")

        #                 # FOR DELIVERABLE 4, UNCOMMENT THIS
        #                 # self.turn() 
        #     else:
        #         self.follow_the_line()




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

        if self.ang_elapsed < self.angular_duration:  # "turn"
            self.get_logger().info("WEEWOOWEEWOO TURNING IN")
            twist_stamped.twist.linear.x = 0.0
            twist_stamped.twist.angular.z = self.turn_speed
            self.cmd_pub.publish(twist_stamped)
            self.ang_elapsed += self.period
        elif self.ang_elapsed < 2*self.angular_duration:  # "turn"
            twist_stamped.twist.linear.x = 0.0
            twist_stamped.twist.angular.z = - self.turn_speed
            self.cmd_pub.publish(twist_stamped)
            self.ang_elapsed += self.period
        else:
            self.ang_elapsed = 0
            self.doturn = 0
            self.dotheturn = 0
 
        # BRING BACK WHEN FIRST LOOP WORKS
        # while self.ang_elapsed < self.forward_duration + self.angular_duration:  # "turn"
        #     twist_stamped.twist.linear.x = 0.0
        #     twist_stamped.twist.angular.z = - self.angular_speed
        #     self.cmd_pub.publish(twist_stamped)
        #     self.state_elapsed += self.period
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
                belief_pred[i] = self.state_model[0][0] * belief[(i+1)%11]  + self.state_model[1][0] * belief[i] + self.state_model[2][0] * belief[(i-1)%11]
            elif u == 0:
                belief_pred[i] = self.state_model[0][1] * belief[(i+1)%11] + self.state_model[1][1] * belief[i] + self.state_model[2][1] * belief[(i-1)%11]
            else:
                belief_pred[i] = self.state_model[0][2] * belief[(i+1)%11] + self.state_model[1][2] * belief[i] + self.state_model[2][2] * belief[(i-1)%11]
        return belief_pred  

    def correction(self, belief_pred, z):
        belief_corr = [0] * len(belief_pred)
        for i in range(len(belief_corr)):
            if i == 2 or i == 6 or i == 10:
                #yellow
                a  = 2 
            elif i == 3 or i== 4 :
                #green
                a = 1
            elif i == 0 or i == 1 or i == 8:
                #blue
                a = 0
            elif i == 5 or i == 7 or i == 9: 
                #orange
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
