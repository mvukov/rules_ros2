from xml.etree import ElementTree

import pytest


def _canonical(root: ElementTree.Element) -> str:
    return ElementTree.tostring(root, encoding='unicode', method='xml')


@pytest.mark.parametrize('urdf_file_name, expected_xml', [
    ('ros2/test/xacro/test_urdf/model.urdf', """
<xml>
  <a foo="1 1.0"/>
  <b bar="2 2.0"/>
</xml>
"""),
    ('ros2/test/xacro/test_include/model.urdf', """
<xml>
  <a foo="1 1.0"/>
</xml>
"""),
    ('ros2/test/xacro/test_with_params/model.urdf', """
<xml>
  <a foo="bar"/>
</xml>
"""),
],
                         ids=['urdf', 'include', 'with_params'])
def test_xacro(urdf_file_name, expected_xml):
    actual = _canonical(ElementTree.parse(urdf_file_name).getroot())
    assert actual == _canonical(ElementTree.fromstring(expected_xml))
