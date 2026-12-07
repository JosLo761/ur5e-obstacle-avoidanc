"""Optional editorial tool: turn the template's MathML into STIX math SVG.

Edit an expression in the accessible MathML of the template and keep its TeX
annotation in agreement. This tool is NOT a simulation dependency. The delivered template already
contains its vector equations, so run_demo.sh --complete still uses only the
existing project packages. Run this script only after editing a formula:
    python -m pip install -r website/requirements-website-math.txt
    python website/typeset_website_math.py
    python build_homepage.py

The visible equations are SVG paths and need no web font or online service.
Accessible, normalized MathML and the original TeX remain alongside each SVG.
"""

from copy import deepcopy
from html import escape
from pathlib import Path
import re
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def normalized_math(math):
    """Extract presentation MathML and repair compound subscript labels.

    Some pre-renderers emit a function name plus an invisible function-call
    marker as separate subscript children. MathML requires one child for the
    base and one for the index. A label such as 'max' is text, not a function
    application. Group compound indices and remove that marker from labels.
    """
    source = ET.fromstring(math)
    semantics = list(source)[0]
    tex = next((node.text for node in semantics
                if node.tag.rsplit('}', 1)[-1] == 'annotation'), '') or ''
    body = deepcopy(list(semantics)[0])
    for node in body.iter():
        node.tag = node.tag.rsplit('}', 1)[-1]
    for node in list(body.iter()):
        if node.tag in ['msub', 'msup'] and len(node) > 2:
            base, *index_nodes = list(node)
            label = ''.join(''.join(child.itertext()) for child in index_nodes).replace('\u2061', '')
            if label in ['min', 'max']:
                index = ET.Element('mtext')
                index.text = label
            else:
                index = ET.Element('mrow')
                index.extend(index_nodes)
            node[:] = [base, index]
    clean = ET.Element('math', {'display': source.get('display', 'inline')})
    clean.append(body)
    return clean, tex


def typeset(match, number, renderer):
    """Create one responsive equation with unique glyph IDs and its source."""
    source = match.group(1)
    clean, tex = normalized_math(source)
    block = clean.get('display') == 'block'
    # Split independent statements at explicit TeX spacing boundaries. Each
    # remains an unbroken SVG, while CSS can wrap between statements on phones.
    body = list(clean)[0]
    pieces, current = [], []
    for child in list(body):
        if child.tag == 'mspace' and child.get('width') in ['1em', '2em'] and current:
            if current[-1].tag == 'mo' and current[-1].text == ',':
                current.pop()
            part = ET.Element('math', {'display': 'block'})
            row = ET.SubElement(part, 'mrow'); row.extend(deepcopy(current))
            pieces.append(part); current = []
        else:
            current.append(child)
    if current:
        part = ET.Element('math', {'display': clean.get('display', 'inline')})
        row = ET.SubElement(part, 'mrow'); row.extend(deepcopy(current))
        pieces.append(part)
    if not block:
        pieces = [clean]
    # The central law is easier to present as its projector and the sum of
    # primary/secondary velocities. The full original expression is retained
    # as accessible MathML, and the basic law defines qdot_b immediately above.
    if tex.startswith('N=I_6-J^+J,'):
        pieces = [renderer.Latex(formula, size=28).mathml for formula in
                  [r'N=I_6-J^+J', r'\dot q_d=\dot q_b+\beta Nw']]
    output = []
    align = 0
    for piece_index, piece in enumerate(pieces):
        svg = renderer.Math(piece, size=28).svgxml()
        width, height = float(svg.get('width')), float(svg.get('height'))
        _, y0, _, _ = [float(value) for value in svg.get('viewBox').split()]
        align = -(y0 + height) / 28
        svg.set('width', f'{width / 28:.5f}em')
        svg.set('height', f'{height / 28:.5f}em')
        svg.set('aria-hidden', 'true'); svg.set('focusable', 'false')
        svg.set('fill', 'currentColor')
        serialized = ET.tostring(svg, encoding='unicode')
        for old in sorted(set(re.findall(r'\bid="([^"]+)"', serialized)), key=len, reverse=True):
            new = f'math-{number:03d}-{piece_index}-{old}'
            serialized = serialized.replace(f'id="{old}"', f'id="{new}"')
            serialized = serialized.replace(f'="#{old}"', f'="#{new}"')
            serialized = serialized.replace(f'url(#{old})', f'url(#{new})')
        output.append(serialized)
    serialized = ''.join(output)
    # Keep semantic MathML valid and retain the original editable TeX.
    accessible = ET.Element('math', {'xmlns': 'http://www.w3.org/1998/Math/MathML',
                                      'display': clean.get('display', 'inline')})
    semantics = ET.SubElement(accessible, 'semantics')
    semantics.append(deepcopy(list(clean)[0]))
    ET.SubElement(semantics, 'annotation', {'encoding': 'application/x-tex'}).text = tex
    assist = ET.tostring(accessible, encoding='unicode')
    mode = 'math-block' if block else 'math-inline'
    style = '' if block else f' style="vertical-align:{align:.5f}em"'
    return (f'<span class="math-typeset {mode}" data-math-index="{number}"{style}>'
            f'{serialized}<span class="math-assist">{assist}</span></span>')


def main():
    try:
        import ziamath
    except ImportError as error:
        raise SystemExit('Optional equation editing requires: pip install -r website/requirements-website-math.txt') from error
    template = ROOT / 'website' / 'homepage_template.html'
    text = template.read_text()
    # Refresh an already-typeset template from its accessible equation source.
    # The SVG paths themselves are generated output, not the editing surface.
    existing = r'<span class="math-typeset [^"]+"[^>]*>.*?<span class="math-assist">(<math\b.*?</math>)</span></span>'
    text = re.sub(existing, lambda match: '<span class="katex">' + match.group(1) + '</span>', text, flags=re.S)
    pattern = r'<span class="katex">(<math\b.*?</math>)</span>'
    counter = 0

    def replace(match):
        nonlocal counter
        counter += 1
        return typeset(match, counter, ziamath)

    text = re.sub(pattern, replace, text, flags=re.S)
    if not counter:
        print('No untypeset equations found; the vector equations are already prepared.')
        return
    template.write_text(text)
    print(f'Typeset {counter} equations as self-contained STIX SVG paths.')


if __name__ == '__main__':
    main()
