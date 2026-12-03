from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[3]


def test_temperature_tree_fails_on_an_empty_route():
    tree_path = ROOT / 'src' / 'bt_executor' / 'trees' / 'temperature_logging.xml'

    root = ET.parse(tree_path).getroot()
    parse_nodes = list(root.iter('ParseWaypoints'))
    loop_nodes = list(root.iter('LoopString'))
    temperature_nodes = list(root.iter('LogTemperature'))

    assert root.attrib['main_tree_to_execute'] == 'temperature_logging.xml'
    assert parse_nodes[0].attrib['raw_waypoints'] == '{waypoints}'
    assert loop_nodes[0].attrib['queue'] == parse_nodes[0].attrib['waypoint_queue']
    # Do not rely on payload validation alone: zero waypoints must not "succeed".
    assert loop_nodes[0].attrib['if_empty'] == 'FAILURE'
    assert temperature_nodes[0].attrib['logfile_path'] == '{logfile_path}'
