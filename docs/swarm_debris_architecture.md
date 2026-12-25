# Autonomous Water Debris Collection Swarm Architecture

## Boats
- Master Boat: wamv0 (coordinates tasks, receives dashboard text/voice commands, queries agent capacity)
- Agent 1: wamv1 (detects debris/fish/rocks, estimates capacity, collects debris)
- Agent 2: wamv2 (detects debris/fish/rocks, estimates capacity, collects debris)

## YOLOv8 Classes
- plastic_bottle (collect)
- plastic_bag (collect)
- fish (do not collect / protect)
- rock (obstacle / avoid)

## Core ROS 2 Topics
- /<boat>/detections
- /swarm/debris_report
- /swarm/capacity_request
- /swarm/capacity_response
- /swarm/task_cmd
- /dashboard/chatbot_cmd
- /<boat>/viz_image
