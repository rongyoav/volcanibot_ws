#!/bin/bash

# ROS 2 Diagnostic Script
# Shows all publishers, subscribers, topics, and nodes

echo "=========================================="
echo "ROS 2 DIAGNOSTIC REPORT"
echo "=========================================="
echo ""

echo "--- ALL NODES ---"
ros2 node list
echo ""

echo "--- ALL TOPICS ---"
ros2 topic list
echo ""

echo "--- TOPICS WITH PUBLISHERS/SUBSCRIBERS ---"
for topic in $(ros2 topic list); do
    echo ""
    echo "Topic: $topic"
    echo "  Message Type:"
    ros2 topic info $topic | grep "Type:" || echo "    (unknown)"
    
    # Get publishers with verbose info
    echo "  Publishers:"
    pub_count=$(ros2 topic info $topic 2>/dev/null | grep "Publisher count:" | awk '{print $3}')
    if [ -z "$pub_count" ] || [ "$pub_count" = "0" ]; then
        echo "    (none)"
    else
        # Use verbose mode to get node names
        ros2 topic info $topic -v 2>/dev/null | grep -A 30 "Publisher" | grep "Node name:" | sed 's/.*Node name: /    - /' || echo "    (unable to get node names)"
    fi
    
    # Get subscribers with verbose info
    echo "  Subscribers:"
    sub_count=$(ros2 topic info $topic 2>/dev/null | grep "Subscription count:" | awk '{print $3}')
    if [ -z "$sub_count" ] || [ "$sub_count" = "0" ]; then
        echo "    (none)"
    else
        # Use verbose mode to get node names
        ros2 topic info $topic -v 2>/dev/null | grep -A 30 "Subscription" | grep "Node name:" | sed 's/.*Node name: /    - /' || echo "    (unable to get node names)"
    fi
done

echo ""
echo "--- NODE DETAILS ---"
for node in $(ros2 node list); do
    echo ""
    echo "Node: $node"
    ros2 node info $node
done

echo ""
echo "=========================================="
echo "DIAGNOSTIC COMPLETE"
echo "=========================================="
