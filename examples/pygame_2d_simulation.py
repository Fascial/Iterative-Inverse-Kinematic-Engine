import os
import sys
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import math
import pygame
from iik_engine import Robotic_Arm

class Simulation:
    def __init__(self):
        pygame.init()
        self.width, self.height = 1000, 800
        self.window = pygame.display.set_mode((self.width, self.height))
        pygame.display.set_caption("Iterative Inverse Kinematics Simulation")
        
        self.num_links = 5
        self.link_len = 0.75
        self.lr = 0.1
        self.iterations = 100
        self.scale = 80 # pixels per cartesian unit
        
        self.arm = Robotic_Arm([self.link_len for _ in range(self.num_links)])
        self.angles = [math.pi / 4 for _ in range(self.num_links)]
        
        self.target_pos_cartesian = [0.0, 0.0]
        self.tracking = True
        
        self.font = pygame.font.SysFont("Consolas", 14)
        self.clock = pygame.time.Clock()
        self.run = True

    def reset_arm(self):
        self.arm = Robotic_Arm([self.link_len for _ in range(self.num_links)])
        self.angles = [math.pi / 4 for _ in range(self.num_links)]

    def transform_to_pygame(self, pos):
        return (
            int(pos[0] * self.scale + self.width / 2),
            int(-pos[1] * self.scale + self.height / 2)
        )

    def transform_to_cartesian(self, pos):
        return (
            (pos[0] - self.width / 2) / self.scale,
            -(pos[1] - self.height / 2) / self.scale
        )

    def handle_events(self):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.run = False
                
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    self.tracking = not self.tracking
                elif event.key == pygame.K_r:
                    self.reset_arm()
                elif event.key == pygame.K_UP:
                    self.lr = min(1.0, self.lr + 0.05)
                elif event.key == pygame.K_DOWN:
                    self.lr = max(0.01, self.lr - 0.05)
                elif event.key == pygame.K_RIGHT:
                    self.iterations += 10
                elif event.key == pygame.K_LEFT:
                    self.iterations = max(10, self.iterations - 10)
                elif event.key == pygame.K_w:
                    self.num_links += 1
                    self.reset_arm()
                elif event.key == pygame.K_s:
                    self.num_links = max(1, self.num_links - 1)
                    self.reset_arm()
                elif event.key == pygame.K_d:
                    self.link_len += 0.05
                    self.reset_arm()
                elif event.key == pygame.K_a:
                    self.link_len = max(0.1, self.link_len - 0.05)
                    self.reset_arm()
                    
        if self.tracking and pygame.mouse.get_pressed()[0]:
            self.target_pos_cartesian = self.transform_to_cartesian(pygame.mouse.get_pos())

    def update_logic(self):
        if self.tracking:
            self.angles = self.arm.find_angles(
                self.target_pos_cartesian,
                lr=self.lr,
                prev_angles=self.angles,
                iterations=self.iterations,
            )

    def draw_grid(self):
        self.window.fill((20, 20, 25))
        
        grid_color = (40, 40, 50)
        axis_color = (100, 100, 120)
        
        for x in range(0, self.width, self.scale):
            pygame.draw.line(self.window, grid_color, (x, 0), (x, self.height))
        for y in range(0, self.height, self.scale):
            pygame.draw.line(self.window, grid_color, (0, y), (self.width, y))
            
        origin_x, origin_y = self.width // 2, self.height // 2
        pygame.draw.line(self.window, axis_color, (origin_x, 0), (origin_x, self.height), 2)
        pygame.draw.line(self.window, axis_color, (0, origin_y), (self.width, origin_y), 2)

    def draw_arm(self):
        joint_positions = self.arm.get_link_pos(self.angles)
        
        base_pos = self.transform_to_pygame((0, 0))
        pygame.draw.circle(self.window, (150, 150, 150), base_pos, 15)
        pygame.draw.circle(self.window, (50, 50, 50), base_pos, 10)
        
        max_reach = self.num_links * self.link_len * self.scale
        pygame.draw.circle(self.window, (50, 60, 70), base_pos, int(max_reach), 1)

        for i in range(self.num_links):
            p1 = self.transform_to_pygame(joint_positions[i])
            p2 = self.transform_to_pygame(joint_positions[i + 1])
            
            color_ratio = i / max(1, (self.num_links - 1))
            r = int(100 + 155 * color_ratio)
            g = int(200 - 100 * color_ratio)
            b = 250
            
            pygame.draw.line(self.window, (r, g, b), p1, p2, 8)
            pygame.draw.circle(self.window, (255, 200, 0), p2, 6)

        target_pg = self.transform_to_pygame(self.target_pos_cartesian)
        pygame.draw.circle(self.window, (255, 50, 50), target_pg, 10, 2)
        pygame.draw.line(self.window, (255, 50, 50), (target_pg[0]-15, target_pg[1]), (target_pg[0]+15, target_pg[1]), 2)
        pygame.draw.line(self.window, (255, 50, 50), (target_pg[0], target_pg[1]-15), (target_pg[0], target_pg[1]+15), 2)

    def draw_hud(self):
        fps = self.clock.get_fps()
        current_pos = self.arm.calculate_pos(self.angles)
        error = math.sqrt(self.arm.calculate_loss(self.angles, self.target_pos_cartesian))
        
        hud_texts = [
            f"FPS: {fps:.1f}",
            f"Status: {'Tracking (Hold Left Click)' if self.tracking else 'Paused'}",
            f"Error: {error:.4f}",
            "",
            "Update Parameters",
            f"UP/DOWN     Learning Rate : {self.lr:.2f}",
            f"LEFT/RIGHT  Iterations    : {self.iterations}",
            f"W/S         Num Links     : {self.num_links}",
            f"A/D         Link Length   : {self.link_len:.2f}",
            f"SPACE       Toggle Tracking",
            f"R           Reset Arm",
            "",
            "State",
            f"Target : ({self.target_pos_cartesian[0]:.2f}, {self.target_pos_cartesian[1]:.2f})",
            f"Current: ({current_pos[0]:.2f}, {current_pos[1]:.2f})"
        ]

        panel_rect = pygame.Rect(10, 10, 300, 380 + len(self.angles) * 20)
        s = pygame.Surface((panel_rect.width, panel_rect.height), pygame.SRCALPHA)
        s.fill((0, 0, 0, 180))
        self.window.blit(s, (10, 10))

        y_offset = 20
        for text in hud_texts:
            surface = self.font.render(text, True, (220, 220, 220))
            self.window.blit(surface, (20, y_offset))
            y_offset += 20

        y_offset += 10
        surface = self.font.render("Joint Angles (rad):", True, (220, 220, 220))
        self.window.blit(surface, (20, y_offset))
        y_offset += 20
        
        for i, angle in enumerate(self.angles):
            surface = self.font.render(f"  J{i}: {angle:.2f}", True, (220, 220, 220))
            self.window.blit(surface, (20, y_offset))
            y_offset += 20

    def start(self):
        while self.run:
            self.clock.tick(60)
            self.handle_events()
            self.update_logic()
            
            self.draw_grid()
            self.draw_arm()
            self.draw_hud()
            
            pygame.display.update()
            
        pygame.quit()

if __name__ == "__main__":
    sim = Simulation()
    sim.start()
