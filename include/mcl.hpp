#pragma once

#include "point.hpp"
#include "particle.hpp"
#include "distance.hpp"
#include "robot.hpp"

#include <cmath>
#include <memory>
#include <vector>
#include <random>
#include <algorithm>


class mcl 
{
    private:
        double width = 144.0;
        double height = 144.0;
        
        Point robot_position;
        double robot_heading;
        
        Point robot_position_delta;  
        bool heading_changed;

        std::vector<particle> particles;
        std::unique_ptr<Robot> pRobot;

        double cashed_sin_1;
        double cashed_cos_1;

        double cashed_sin_2;
        double cashed_cos_2;

    std::uniform_real_distribution<double> resample_dist;

    // noise parameters
    double motion_noise_std = 0.02; // inches
    double resample_jitter_std = 0.001; // inches

    public:
                // construct an MCL instance with a given particle count and optional robot
                mcl(size_t particle_count = 100, std::unique_ptr<Robot> robot = nullptr,
                        double motion_noise = 0.5, double resample_jitter = 0.5)
                        : robot_position({0.0, 0.0}), robot_heading(0.0), robot_position_delta({0.0,0.0}), heading_changed(true),
                            particles(), pRobot(nullptr), cashed_sin_1(0.0), cashed_cos_1(1.0), cashed_sin_2(0.0), cashed_cos_2(1.0), resample_dist(0.0, 1.0),
                            motion_noise_std(motion_noise), resample_jitter_std(resample_jitter)
        {
            // initialize particles uniformly across the map using rng()
            particles.reserve(particle_count);
            std::uniform_real_distribution<double> ux(0.0, width);
            std::uniform_real_distribution<double> uy(0.0, height);

            for (int i = 0; i < sqrt(particle_count); ++i) {
                for (int j = 0; j < sqrt(particle_count); ++j) {
                    Point p{(double) i * (144.0 / sqrt(particle_count)), (double) j*(144.0 / sqrt(particle_count))};
                    particles.emplace_back(p, 1.0 / particle_count);
                }
            }

            if (robot) {
                pRobot = std::move(robot);
            } else {
                // default robot at center facing 0 radians
                pRobot = std::make_unique<Robot>(width/2.0 + 6, height/2.0, M_PI / 4.0);
            }
            // sync internal robot state with actual robot
            robot_position = pRobot->get_position();
            robot_heading = pRobot->get_heading();
             
            // mark caches as changed so update() recomputes trig
            heading_changed = true;
        }
        

        void set_robot_state(Point position, double heading, bool radians = false) 
        {
            robot_position_delta = position - robot_position;
            robot_position = position;

            if (!radians) 
            {
                heading = heading * M_PI / 180.0;
            }

            heading_changed = (heading != robot_heading);
            robot_heading = heading; 
        }


        void update()
        {
            // Cache Sine and Cosine values if heading changed
            if (heading_changed) 
            {
                cashed_sin_1 = std::sin(robot_heading);
                cashed_cos_1 = std::cos(robot_heading);

                cashed_sin_2 = std::sin(robot_heading - M_PI_2);
                cashed_cos_2 = std::cos(robot_heading - M_PI_2);
            }

            // Update particles and recalculate weights
            double total_probability = 0.0;

            // distributions for motion and jitter
            std::normal_distribution<double> motion_noise_dist(0.0, motion_noise_std);
            std::normal_distribution<double> jitter_dist(0.0, resample_jitter_std);

            double forwards_sensor_reading = pRobot->get_forward_sensor_reading();
            double right_sensor_reading = pRobot->get_right_sensor_reading();

            for (auto& particle : particles) 
            {
                // apply intended motion
                particle.move(robot_position_delta);

                // apply Gaussian motion noise
                Point noise{motion_noise_dist(rng()), motion_noise_dist(rng())};
                particle.move(noise);

                double distance_forwards = get_distance_to_wall(particle.get_position(), cashed_cos_1, cashed_sin_1);
                double distance_right = get_distance_to_wall(particle.get_position(), cashed_cos_2, cashed_sin_2);
            
                const double distance_sensor_deviation = 25 / 25.4; // 25 mm in inches


                double probability = std::exp(
                    -std::pow(forwards_sensor_reading - distance_forwards, 2) / (2 * std::pow(distance_sensor_deviation, 2)) 
                    -std::pow(right_sensor_reading - distance_right, 2) / (2 * std::pow(distance_sensor_deviation, 2))
                );

                particle.set_weight(probability);

                total_probability += probability;
            }

            for (auto& particle : particles) 
            {
                particle.normalize(total_probability);
            }
          
            // --- Build CDF ---
            std::vector<double> cdf(particles.size());
            cdf[0] = particles[0].get_weight();
            for (size_t i = 1; i < particles.size(); i++) {
                cdf[i] = cdf[i - 1] + particles[i].get_weight();
            }

            // --- Resample ---
            std::vector<particle> new_particles;
            new_particles.reserve(particles.size());

            for (size_t i = 0; i < particles.size(); i++) {
                
                double r = resample_dist(rng());  // uniform random in [0,1]

                // Binary search for r in the CDF
                size_t idx = std::lower_bound(cdf.begin(), cdf.end(), r) - cdf.begin();

                // Copy particle, but reset its weight to uniform
                particle p = particles[idx];
                p.set_weight(1.0 / particles.size());

                // add small jitter to avoid duplicate particles collapsing immediately
                Point jitter{jitter_dist(rng()), jitter_dist(rng())};
                p.move(jitter);

                new_particles.push_back(p);
            }

            // Replace old particle set
            particles = new_particles;

        }

    // lightweight accessors for testing
    size_t get_particle_count() const { return particles.size(); }

    // return a copy of particle at index (caller should check bounds)
    particle get_particle(size_t idx) const { return particles[idx]; }
};
