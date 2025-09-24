# Copyright 2023 iwatake2222
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Utility class for polling ROS statistics from running ROS graph using Agnocast
"""

import subprocess
import re
import time
import threading
from .ros2networkx import Ros2Networkx
from .logger_factory import LoggerFactory

logger = LoggerFactory.create(__name__)


class AgnocastNetworkx(Ros2Networkx):
  """Utility class for polling ROS statistics from running ROS graph using Agnocast"""
  def __init__(self, node_name='AgnocastNetworkx'):
    # Initialize parent class to get rqt_graph functionality
    super().__init__(node_name)
    self.source_cmd = "source /opt/ros/humble/setup.bash && source /home/koichiimai/Agnocast/autoware/install/setup.bash && "

  def run_command(self, cmd, timeout=5):
    """Run a shell command with ROS2/Agnocast environment"""
    full_cmd = f"bash -c '{self.source_cmd}{cmd}'"
    try:
      result = subprocess.run(full_cmd, shell=True, capture_output=True, text=True, timeout=timeout)
      return result.stdout
    except subprocess.TimeoutExpired:
      logger.warning(f"Command timed out: {cmd}")
      return ""


  def save_graph(self, filename: str = None) -> str:
    """Save dot graph with Agnocast enhancements"""
    logger.info('Generating graph using rqt_graph (fast)...')

    # Get the base graph using parent class (fast)
    # Save to temp.dot first as the parent class expects
    dotcode = super().save_graph('temp.dot')

    logger.info('Enhancing with Agnocast information...')

    # Get all nodes in the system
    all_nodes = self.get_all_nodes()

    # Find nodes that are in the base graph
    nodes_in_graph = self.extract_nodes_from_dotcode(dotcode)

    # Find missing nodes (those with only Agnocast pub/sub)
    missing_nodes = all_nodes - nodes_in_graph

    # Get Agnocast topics
    agnocast_topics = self.get_agnocast_topics()

    # Get Agnocast connections using smart detection
    logger.info('Checking Agnocast connections...')
    agnocast_connections = self.get_agnocast_node_connections_optimized(all_nodes, agnocast_topics)

    # Also check missing nodes for Agnocast connections
    if missing_nodes:
      logger.info(f'Found {len(missing_nodes)} nodes not in base graph, checking for Agnocast connections...')
      for node in missing_nodes:
        if node not in agnocast_connections:  # Only check if not already checked
          try:
            output = self.run_command(f"ros2 node info_agnocast {node}", timeout=2)
            publishers = []
            subscribers = []
            current_section = None

            for line in output.splitlines():
              if 'Publishers:' in line:
                current_section = 'publishers'
              elif 'Subscribers:' in line:
                current_section = 'subscribers'
              elif 'Service Servers:' in line or 'Service Clients:' in line:
                current_section = None
              elif current_section and ':' in line and '/' in line:
                topic = line.split(':')[0].strip()
                if '(Agnocast)' in line:
                  if current_section == 'publishers':
                    publishers.append(topic)
                  elif current_section == 'subscribers':
                    subscribers.append(topic)

            if publishers or subscribers:
              agnocast_connections[node] = {
                'publishers': publishers,
                'subscribers': subscribers
              }
              logger.debug(f"Missing node {node}: {len(publishers)} Agnocast publishers, {len(subscribers)} Agnocast subscribers")
          except Exception as e:
            logger.warning(f"Failed to get Agnocast info for missing node {node}: {e}")

      # Add missing nodes to the graph
      dotcode = self.add_missing_nodes_to_dot(dotcode, missing_nodes)

    # Add Agnocast edges that don't exist in the base graph
    if agnocast_connections:
      dotcode = self.add_agnocast_edges(dotcode, agnocast_connections)

    # Apply green styling to Agnocast connections that are already in the graph
    dotcode = self.inject_agnocast_styling_simple(dotcode, agnocast_topics)

    # Always save to temp.dot for GUI mode compatibility
    with open('temp.dot', encoding='UTF8', mode='w') as dot_file:
      dot_file.write(dotcode)

    # Also save to the specified filename if provided
    if filename and filename != 'temp.dot':
      with open(filename, encoding='UTF8', mode='w') as dot_file:
        dot_file.write(dotcode)

    return dotcode

  def get_all_nodes(self):
    """Get all nodes in the system using ros2 node list"""
    output = self.run_command("ros2 node list")
    nodes = set()
    for line in output.splitlines():
      node = line.strip()
      if node and node != f'/{self.node_name_}':  # Exclude our own temporary node
        nodes.add(node)
    logger.info(f'Found {len(nodes)} total nodes in the system')
    return nodes

  def extract_nodes_from_dotcode(self, dotcode):
    """Extract node names from the dot code"""
    nodes = set()
    import re

    # Handle multi-line node definitions from rqt_graph
    lines = dotcode.splitlines()
    i = 0
    while i < len(lines):
      line = lines[i]
      # Check for node definition start (e.g., n___node_name [URL=...)
      if re.match(r'^\s*n_+[\w]+\s*\[', line):
        # Find the label in the next few lines
        node_lines = [line]
        j = i + 1
        while j < len(lines) and not re.match(r'^\s*n_+[\w]+\s*\[', lines[j]) and '];' not in lines[j-1]:
          node_lines.append(lines[j])
          j += 1

        # Extract label from the collected lines
        full_node = '\n'.join(node_lines)
        label_match = re.search(r'label="([^"]+)"', full_node)
        if label_match:
          nodes.add(label_match.group(1))

        i = j
      else:
        i += 1

    logger.info(f'Found {len(nodes)} nodes in the base graph')
    return nodes

  def get_agnocast_node_connections_optimized(self, nodes, agnocast_topics):
    """Get Agnocast publishers and subscribers for nodes - smart detection"""
    connections = {}
    nodes_to_check = set()

    # Step 1: Get nodes involved in active Agnocast topics
    topic_info = {}
    for topic in agnocast_topics:
      try:
        output = self.run_command(f"ros2 topic info {topic} -v", timeout=3)
        publishers = []
        subscribers = []
        current_section = None

        for line in output.splitlines():
          if 'Publisher count:' in line:
            current_section = 'publishers'
          elif 'Subscription count:' in line:
            current_section = 'subscribers'
          elif 'Node name:' in line and current_section:
            node_name = line.split('Node name:')[1].strip()
            # Get the namespace from the next line or construct full node name
            if current_section == 'publishers':
              publishers.append(node_name)
            elif current_section == 'subscribers':
              subscribers.append(node_name)
          elif 'Node namespace:' in line and current_section:
            # Combine namespace with the last added node name
            namespace = line.split('Node namespace:')[1].strip()
            if current_section == 'publishers' and publishers:
              # Update the last publisher with full path
              publishers[-1] = f"{namespace}/{publishers[-1]}" if namespace != '/' else f"/{publishers[-1]}"
              nodes_to_check.add(publishers[-1])
            elif current_section == 'subscribers' and subscribers:
              # Update the last subscriber with full path
              subscribers[-1] = f"{namespace}/{subscribers[-1]}" if namespace != '/' else f"/{subscribers[-1]}"
              nodes_to_check.add(subscribers[-1])

        topic_info[topic] = {'publishers': publishers, 'subscribers': subscribers}
        logger.debug(f"Topic {topic}: {len(publishers)} publishers, {len(subscribers)} subscribers")
      except Exception as e:
        logger.warning(f"Failed to get info for topic {topic}: {e}")

    # Step 2: For nodes found in Agnocast topics, get their complete Agnocast interface
    logger.info(f'Checking complete Agnocast interface for {len(nodes_to_check)} nodes involved in Agnocast topics...')

    for i, node in enumerate(nodes_to_check, 1):
      if i % 5 == 0:
        logger.info(f'  Progress: {i}/{len(nodes_to_check)} nodes checked')

      try:
        output = self.run_command(f"ros2 node info_agnocast {node}", timeout=2)

        # Parse publishers and subscribers
        publishers = []
        subscribers = []
        current_section = None

        for line in output.splitlines():
          if 'Publishers:' in line:
            current_section = 'publishers'
          elif 'Subscribers:' in line:
            current_section = 'subscribers'
          elif 'Service Servers:' in line or 'Service Clients:' in line:
            current_section = None
          elif current_section and ':' in line and '/' in line:
            # Extract topic name
            topic = line.split(':')[0].strip()
            if '(Agnocast' in line:  # Matches both "(Agnocast)" and "(Agnocast enabled)"
              if current_section == 'publishers':
                publishers.append(topic)
              elif current_section == 'subscribers':
                subscribers.append(topic)

        if publishers or subscribers:
          connections[node] = {
            'publishers': publishers,
            'subscribers': subscribers
          }
          logger.debug(f"Node {node}: {len(publishers)} Agnocast publishers, {len(subscribers)} Agnocast subscribers")

      except Exception as e:
        logger.warning(f"Failed to get Agnocast info for node {node}: {e}")

    logger.info(f'Found complete Agnocast connections for {len(connections)} nodes')
    return connections

  def get_agnocast_node_connections(self, nodes):
    """Get Agnocast publishers and subscribers for all nodes"""
    connections = {}
    logger.info(f'Checking Agnocast connections for {len(nodes)} nodes...')

    for i, node in enumerate(nodes, 1):
      if i % 10 == 0:
        logger.info(f'  Progress: {i}/{len(nodes)} nodes checked')
      try:
        # Get node info with Agnocast extensions
        output = self.run_command(f"ros2 node info_agnocast {node}")

        # Parse publishers and subscribers
        publishers = []
        subscribers = []
        current_section = None

        for line in output.splitlines():
          if 'Publishers:' in line:
            current_section = 'publishers'
          elif 'Subscribers:' in line:
            current_section = 'subscribers'
          elif 'Service Servers:' in line or 'Service Clients:' in line or 'Action Servers:' in line or 'Action Clients:' in line:
            current_section = None
          elif current_section and ':' in line and '/' in line:
            # Extract topic name
            topic = line.split(':')[0].strip()
            if '(Agnocast' in line:  # Matches both "(Agnocast)" and "(Agnocast enabled)"
              if current_section == 'publishers':
                publishers.append(topic)
              elif current_section == 'subscribers':
                subscribers.append(topic)

        if publishers or subscribers:
          connections[node] = {
            'publishers': publishers,
            'subscribers': subscribers
          }
          logger.debug(f"Node {node}: {len(publishers)} Agnocast publishers, {len(subscribers)} Agnocast subscribers")

      except Exception as e:
        logger.warning(f"Failed to get info for node {node}: {e}")

    return connections

  def add_missing_nodes_to_dot(self, dotcode, missing_nodes):
    """Add missing nodes to the dot graph"""
    import re
    lines = dotcode.splitlines()

    # Find where to insert new nodes (after graph opening and before first edge)
    insert_index = -1

    # Look for a good insertion point after node definitions start
    for i, line in enumerate(lines):
      # Find the last node definition before edges start
      if re.match(r'^\s*n_+[\w]+\s*\[', line):
        # This is a node definition, update insertion point
        # Find the end of this node definition
        j = i
        while j < len(lines) and '];' not in lines[j]:
          j += 1
        if j < len(lines):
          insert_index = j + 1
      elif '->' in line and insert_index > 0:
        # Found first edge, stop looking
        break

    # If we couldn't find a good spot, insert after the graph opening
    if insert_index == -1:
      for i, line in enumerate(lines):
        if '{' in line:
          insert_index = i + 1
          break

    # Create node definitions for missing nodes
    new_nodes = []
    for node in missing_nodes:
      # Convert node name to dot-safe format, matching the format of other nodes
      node_id = 'n___' + node.replace('/', '__').strip('_')
      # Use multi-line format like other nodes from rqt_graph
      new_nodes.append(f'\t{node_id}\t[URL={node_id},')
      new_nodes.append(f'\t\theight=0.5,')
      new_nodes.append(f'\t\tlabel="{node}",')
      new_nodes.append(f'\t\tpos="100,100",')
      new_nodes.append(f'\t\tshape=ellipse,')
      new_nodes.append(f'\t\ttooltip="{node}",')
      new_nodes.append(f'\t\twidth=2.0];')

    # Insert new nodes into the dot code
    if new_nodes:
      lines[insert_index:insert_index] = new_nodes
      logger.info(f'Added {len(missing_nodes)} missing nodes to the graph')

    return '\n'.join(lines)

  def add_agnocast_edges(self, dotcode, connections):
    """Add Agnocast-only edges to the dot graph"""
    lines = dotcode.splitlines()

    # Build a map of topic -> publishers and topic -> subscribers
    # This includes ALL Agnocast topics, not just active ones
    topic_publishers = {}
    topic_subscribers = {}
    all_agnocast_topics = set()

    for node, info in connections.items():
      for topic in info['publishers']:
        if topic not in topic_publishers:
          topic_publishers[topic] = []
        topic_publishers[topic].append(node)
        all_agnocast_topics.add(topic)

      for topic in info['subscribers']:
        if topic not in topic_subscribers:
          topic_subscribers[topic] = []
        topic_subscribers[topic].append(node)
        all_agnocast_topics.add(topic)

    logger.info(f'Found {len(all_agnocast_topics)} total Agnocast topics across all nodes')

    # Find where to add edges (at the end, before closing brace)
    insert_index = len(lines) - 1
    for i in range(len(lines) - 1, -1, -1):
      if '}' in lines[i]:
        insert_index = i
        break

    # Create edges for ALL Agnocast connections
    new_edges = []
    existing_edges = '\n'.join(lines)
    edge_count = 0

    for topic in all_agnocast_topics:
      publishers = topic_publishers.get(topic, [])
      subscribers = topic_subscribers.get(topic, [])

      # Connect all publishers to all subscribers for this topic
      for pub in publishers:
        for sub in subscribers:
          if pub != sub:  # Don't create self-loops
            # Use the same node ID format as rqt_graph (n___ with __ for /)
            pub_id = 'n___' + pub.replace('/', '__').strip('_')
            sub_id = 'n___' + sub.replace('/', '__').strip('_')

            # Check if this edge already exists (either direction could exist)
            edge_pattern1 = f'{pub_id}\\s*->\\s*{sub_id}'
            edge_pattern2 = f'{sub_id}\\s*->\\s*{pub_id}'  # Check reverse too
            import re
            if not re.search(edge_pattern1, existing_edges):
              # Add new edge with Agnocast topic label
              new_edges.append(f'\t{pub_id} -> {sub_id}\t[URL=topic_3A_{topic.replace("/", "_")},')
              new_edges.append(f'\t\tlabel="{topic}",')
              new_edges.append(f'\t\tcolor=green,')
              new_edges.append(f'\t\tstyle=bold,')
              new_edges.append(f'\t\tpenwidth=2];')
              edge_count += 1

    if new_edges:
      lines[insert_index:insert_index] = new_edges
      logger.info(f'Added {edge_count} new Agnocast edges')

    return '\n'.join(lines)

  def get_agnocast_topics(self):
    """Get list of Agnocast-enabled topics"""
    output = self.run_command("ros2 topic list_agnocast")
    agnocast_topics = set()

    for line in output.splitlines():
      if "(Agnocast enabled)" in line:
        topic = line.replace("(Agnocast enabled)", "").strip()
        agnocast_topics.add(topic)

    logger.info(f'Found {len(agnocast_topics)} Agnocast-enabled topics')
    return agnocast_topics

  def inject_agnocast_styling_simple(self, dotcode, agnocast_topics):
    """Simply style edges based on Agnocast topics"""
    lines = dotcode.splitlines()
    modified_lines = []
    styled_count = 0

    # Create a set of Agnocast topic names for quick lookup
    agnocast_set = set(agnocast_topics)

    # Process the dot file line by line
    # Edges are in multi-line format, so we need to check multiple lines
    i = 0
    while i < len(lines):
      line = lines[i]

      # Check if this is the start of an edge definition
      if '->' in line and '[' in line:
        # This is an edge, look for its label in the next few lines
        edge_lines = [line]
        j = i + 1
        # Collect all lines until we find the closing bracket
        while j < len(lines) and '];' not in lines[j-1]:
          edge_lines.append(lines[j])
          j += 1

        # Check if any line contains a label with an Agnocast topic
        is_agnocast = False
        for edge_line in edge_lines:
          if 'label=' in edge_line:
            # Extract the topic name from the label
            import re
            label_match = re.search(r'label="([^"]+)"', edge_line)
            if label_match:
              topic = label_match.group(1)
              if topic in agnocast_set:
                is_agnocast = True
                logger.debug(f"Found Agnocast topic: {topic}")
                break

        # If this is an Agnocast edge, add styling
        if is_agnocast:
          # Check if color is already set
          has_color = any('color=' in el for el in edge_lines)
          if not has_color:
            # Add color to the last line before the closing bracket
            for k in range(len(edge_lines)):
              if '];' in edge_lines[k]:
                edge_lines[k] = edge_lines[k].replace('];', ',\n\t\tcolor=green,\n\t\tstyle=bold,\n\t\tpenwidth=2];')
                styled_count += 1
                break

        # Add all edge lines to the output
        modified_lines.extend(edge_lines)
        i = j
      else:
        # Not an edge, just add the line as-is
        modified_lines.append(line)
        i += 1

    logger.info(f'Styled {styled_count} Agnocast connections')
    return '\n'.join(modified_lines)

  def extract_agnocast_edges(self, agnocast_topics):
    """Extract edges that involve Agnocast topics from the topic graph"""
    agnocast_edges = set()

    # Read the temporary topics dot file
    try:
      with open('temp_topics.dot', 'r') as f:
        dot_content = f.read()

      # Parse edges that connect to Agnocast topics
      import re
      # Pattern to match edges: node -> topic or topic -> node
      edge_pattern = r'(\w+)\s*->\s*(\w+)\s*\[.*?\];'

      for match in re.finditer(edge_pattern, dot_content, re.DOTALL):
        source = match.group(1)
        target = match.group(2)

        # Check if this edge involves an Agnocast topic
        # Topics in dot files are usually prefixed with underscore
        for topic in agnocast_topics:
          topic_node = '_' + topic.replace('/', '_').strip('_')
          if topic_node == source or topic_node == target:
            # This edge involves an Agnocast topic
            # Find the corresponding node-to-node connection
            agnocast_edges.add((source, target))

    except Exception as e:
      logger.warning(f"Failed to extract Agnocast edges: {e}")

    return agnocast_edges

  def inject_agnocast_styling(self, dotcode, agnocast_edges):
    """Inject Agnocast styling into existing dot code"""
    lines = dotcode.splitlines()
    modified_lines = []

    # Build a mapping of node-to-node connections that are Agnocast-related
    # First, we need to understand the relationship between topics and nodes
    agnocast_node_pairs = set()

    # Read temp_topics.dot to understand the full connections
    try:
      with open('temp_topics.dot', 'r') as f:
        topic_dot = f.read()

      # For each Agnocast edge pair (node->topic or topic->node)
      for edge_pair in agnocast_edges:
        source, target = edge_pair
        # Find what nodes connect through this topic
        # If source is a topic, find all nodes that publish to it
        # If target is a topic, find all nodes that subscribe to it
        import re

        # Find all edges in the topic graph
        for line in topic_dot.splitlines():
          if '->' in line:
            # Extract source and target from edge
            match = re.match(r'\s*(\w+)\s*->\s*(\w+)', line)
            if match:
              s, t = match.groups()
              # If this edge involves our Agnocast topic edge
              if (s == source and t == target) or (s == target and t == source):
                # Look for corresponding node connections
                # Topics connect publishers to subscribers
                if s == source:  # source might be a node publishing
                  # Find all nodes subscribing to target (if it's a topic)
                  for other_line in topic_dot.splitlines():
                    if f'{target} ->' in other_line:
                      other_match = re.match(r'\s*(\w+)\s*->\s*(\w+)', other_line)
                      if other_match and other_match.group(1) == target:
                        # We have a connection: source -> target -> other_node
                        agnocast_node_pairs.add((source, other_match.group(2)))
    except Exception as e:
      logger.warning(f"Failed to build node pair mapping: {e}")

    # Now style edges in the node-node graph
    for line in lines:
      modified = False

      # Check if this line is an edge that should be styled
      if '->' in line:
        import re
        match = re.match(r'\s*(\w+)\s*->\s*(\w+)', line)
        if match:
          source, target = match.groups()
          # Check if this edge is in our Agnocast connections
          if (source, target) in agnocast_node_pairs or (target, source) in agnocast_node_pairs:
            # Add green styling for Agnocast connections
            if 'color=green' not in line and ';' in line:
              line = line.replace(';', ' [color=green, style=bold, penwidth=2];')
              modified = True
              logger.debug(f"Styled Agnocast connection: {source} -> {target}")
            elif 'color=green' not in line and ']' in line:
              line = line.replace(']', ', color=green, style=bold, penwidth=2]')
              modified = True
              logger.debug(f"Styled Agnocast connection: {source} -> {target}")

      modified_lines.append(line)

    # Count how many connections were styled
    styled_count = sum(1 for line in modified_lines if 'color=green' in line)
    logger.info(f'Styled {styled_count} Agnocast connections')

    return '\n'.join(modified_lines)


def main():
  """test code"""
  node_name = 'AgnocastNetworkx'
  agnocast_networkx = AgnocastNetworkx(node_name=node_name)
  agnocast_networkx.save_graph('./test_agnocast.dot')
  agnocast_networkx.shutdown()
  logger.info('Test completed - check test_agnocast.dot')


if __name__ == '__main__':
  main()