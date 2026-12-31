import subprocess
import os
import re
import glob
import json
import shutil
import sys
import html
import xml.etree.ElementTree as ET
from collections import Counter
from datetime import datetime

# Configure BSP subdirectories to scan for header include paths.
# Paths use POSIX separators; os.path.join/glob handle them on Linux and
# Windows alike.
INCLUDE_SCAN_SUBDIRS = {
    'Library/CMSIS/Include',
    'Library/CMSIS/Core/Include',
    'Library/Device/**/Include',
    'Library/StdDriver/inc',
    'ThirdParty/FatFs/src/',
}

# Directory containing this script and its configuration files. The original
# Windows version assumed the current working directory was the tool folder;
# on a Linux runner the script is invoked from the BSP checkout instead.
CPPCHECK_ABS_PATH = os.path.dirname(os.path.abspath(__file__))
EXCLUDED_CPPCHECK_ISSUES = {'checkersReport'}

# MISRA-C rules suppressed by the original Windows configuration
# (cppcheck-misra.json). Keep this list in sync with the analysis policy;
# do not add rules here just to make CI green.
MISRA_SUPPRESS_RULES = (
    '1.3,11.4,11.6,13.5,14.4,15.5,20.10,21.1,2.3,2.4,2.5,8.7,19.2'
)

# Pin one deterministic analysis configuration per branch. The Windows
# tool used --force, which makes cppcheck enumerate every #ifdef
# configuration of every file (97 configurations for ks.c alone, each
# re-running the MISRA addon); that does not finish in CI time and most
# enumerated configurations are not the target compiler anyway. Instead
# detect the branch's Cortex-M core from its device header
# (core_cm0/cm23/cm33/cm55.h) and pin the matching Arm GNU defines, so
# each series is analyzed as its own architecture. Other compiler
# macros are undefined so the CMSIS headers select the GCC path instead
# of erroring out. CODE_ANALYSIS_CORE (cm0/cm23/cm33/cm55) overrides
# detection.
CORE_CONFIG_DEFINES = {
    'cm0': [
        '-D__ARM_ARCH=6',
        '-D__ARM_ARCH_ISA_THUMB=1',
        '-D__ARM_ARCH_6M__=1',
    ],
    'cm23': [
        '-D__ARM_ARCH=8',
        '-D__ARM_ARCH_ISA_THUMB=2',
        '-D__ARM_ARCH_8M_BASE__=1',
        '-D__ARM_FEATURE_CMSE=3',
    ],
    'cm33': [
        '-D__ARM_ARCH=8',
        '-D__ARM_ARCH_ISA_THUMB=2',
        '-D__ARM_ARCH_8M_MAIN__=1',
        '-D__ARM_FEATURE_CMSE=3',
    ],
    'cm55': [
        '-D__ARM_ARCH=8',
        '-D__ARM_ARCH_ISA_THUMB=2',
        '-D__ARM_ARCH_8M_MAIN__=1',
        '-D__ARM_ARCH_8_1M_MAIN__=1',
        '-D__ARM_FEATURE_CMSE=3',
    ],
}
COMMON_CONFIG_DEFINES = [
    '-D__GNUC__',
    "-D__ARM_ARCH_PROFILE='M'",
    '-U__ICCARM__',
    '-U__CC_ARM',
    '-U__ARMCC_VERSION',
    '-U__clang__',
    '-U__ti__',
    '-U__CSMC__',
]


def detect_core_config(base_path):
    """Return (core_name, defines) for the BSP at base_path."""
    import glob
    import re

    core = os.environ.get('CODE_ANALYSIS_CORE', '').strip().lower()
    if core not in CORE_CONFIG_DEFINES:
        core = None
        pattern = os.path.join(
            base_path, 'Library', 'Device', 'Nuvoton', '*', 'Include', '*.h'
        )
        for header in sorted(glob.glob(pattern)):
            try:
                with open(header, encoding='utf-8', errors='replace') as f:
                    match = re.search(r'core_(cm\d+)\.h', f.read())
            except OSError:
                continue
            if match and match.group(1) in CORE_CONFIG_DEFINES:
                core = match.group(1)
                break
    if core is None:
        core = 'cm33'
    return core, COMMON_CONFIG_DEFINES + CORE_CONFIG_DEFINES[core]


# Quiet mode (CODE_ANALYSIS_QUIET=1, set by the CI workflow): only the
# cppcheck "n/total files checked xx% done" progress lines are printed;
# configuration dumps, command echoes, and summary paths are suppressed.
QUIET = os.environ.get('CODE_ANALYSIS_QUIET') == '1'
PROGRESS_LINE = re.compile(r'^\d+/\d+ files checked \d+% done$')


def log(*args, **kwargs):
    if not QUIET:
        print(*args, **kwargs)


def run_cppcheck(cppcheck_cmd):
    """Run cppcheck, forwarding only progress lines in quiet mode."""
    if not QUIET:
        return subprocess.run(cppcheck_cmd, check=False)
    process = subprocess.Popen(
        cppcheck_cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors='replace',
    )
    for line in process.stdout:
        line = line.rstrip('\n')
        if PROGRESS_LINE.match(line):
            print(line, flush=True)
    process.wait()
    return process


def find_cppcheck_binary():
    """Return the cppcheck executable path, or None when not installed."""
    override = os.environ.get('CPPCHECK')
    if override:
        return override
    # Bundled layout (Windows engineer package): cppcheck/cppcheck.exe
    # next to this script, so no installation or PATH setup is needed.
    for bundled in ('cppcheck.exe', 'cppcheck'):
        candidate = os.path.join(CPPCHECK_ABS_PATH, 'cppcheck', bundled)
        if os.path.isfile(candidate):
            return candidate
    return shutil.which('cppcheck')


def find_misra_addon():
    """Locate the MISRA addon shipped with the installed cppcheck."""
    candidates = [os.environ.get('CPPCHECK_MISRA_ADDON', '')]
    cppcheck_binary = find_cppcheck_binary()
    if cppcheck_binary:
        # Source installs (e.g. ~/.local/cppcheck-2.23.0) keep addons under
        # <prefix>/share/Cppcheck/addons next to <prefix>/bin/cppcheck.
        candidates.append(
            os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(cppcheck_binary))),
                'share', 'Cppcheck', 'addons', 'misra.py',
            )
        )
        # Windows installs keep addons next to cppcheck.exe.
        candidates.append(
            os.path.join(
                os.path.dirname(os.path.abspath(cppcheck_binary)),
                'addons', 'misra.py',
            )
        )
    candidates += [
        '/usr/lib/x86_64-linux-gnu/cppcheck/addons/misra.py',
        '/usr/lib/cppcheck/addons/misra.py',
        '/usr/lib64/cppcheck/addons/misra.py',
        '/usr/share/cppcheck/addons/misra.py',
        os.path.join(CPPCHECK_ABS_PATH, 'addons', 'misra.py'),
    ]
    for candidate in candidates:
        if candidate and os.path.isfile(candidate):
            return candidate
    return None


def write_misra_addon_config(output_abs_path):
    """Generate the MISRA addon JSON for the installed cppcheck.

    The rule-text file is optional and is not stored in this repository;
    point MISRA_RULE_TEXTS at a local copy to get full rule headings in
    the report. Without it the addon still reports rule ids.
    """
    addon_path = find_misra_addon()
    if addon_path is None:
        return None

    args = ['--suppress-rules=' + MISRA_SUPPRESS_RULES]
    rule_texts = os.environ.get('MISRA_RULE_TEXTS') or os.path.join(
        CPPCHECK_ABS_PATH, 'MISRA_C_2012_Rules.txt'
    )
    if os.path.isfile(rule_texts):
        args.insert(0, '--rule-texts=' + os.path.abspath(rule_texts))

    config_path = os.path.join(output_abs_path, 'cppcheck-misra-addon.json')
    with open(config_path, 'w', encoding='utf-8') as config_file:
        json.dump({'script': addon_path, 'args': args}, config_file, indent=2)
        config_file.write('\n')
    return config_path

# check if .h or .hpp files exists
def check_h_exists(path):
    """Return True when the target directory contains at least one header file."""
    file_dirs = os.listdir(path)
    for file_dir in file_dirs:
        if os.path.splitext(file_dir)[1] in ['.h']:
            return True
    return False


def add_include_dirs_from_root(include_dirs, scan_root):
    """Recursively add directories under scan_root that contain header files."""
    if not os.path.isdir(scan_root):
        return

    if check_h_exists(scan_root):
        include_dirs.add(scan_root)

    for root, dirs, files in os.walk(scan_root):
        for dir_name in dirs:
            current_path = os.path.join(root, dir_name)
            if check_h_exists(current_path):
                include_dirs.add(current_path)


def collect_include_dirs(base_path, scan_subdirs):
    """Collect include directories from predefined BSP subdirectory patterns."""
    include_dirs = set()
    for subdir in scan_subdirs:
        scan_pattern = os.path.join(base_path, subdir)
        matched_dirs = glob.glob(scan_pattern, recursive=True)

        for scan_root in matched_dirs:
            if os.path.isdir(scan_root):
                include_dirs.add(scan_root)
            add_include_dirs_from_root(include_dirs, scan_root)

    return sorted(include_dirs)


def collect_include_dirs_from_scope_file(base_path, scope_file_path):
    """Collect include directories from paths listed in a scope definition file."""
    include_dirs = set()

    if not os.path.exists(scope_file_path):
        return []

    with open(scope_file_path, 'r', encoding='utf-8') as scope_file:
        for line in scope_file:
            entry = line.strip()
            if not entry:
                continue

            scope_path = os.path.join(base_path, entry.replace('/', os.sep))

            if os.path.isdir(scope_path):
                add_include_dirs_from_root(include_dirs, scope_path)
            elif os.path.isfile(scope_path) and os.path.splitext(scope_path)[1] in ['.h']:
                include_dirs.add(os.path.dirname(scope_path))

    return sorted(include_dirs)


def collect_scope_paths(base_path, scope_file_path):
    """Collect normalized BSP paths listed in a scope definition file."""
    scope_paths = []

    if not os.path.exists(scope_file_path):
        return scope_paths

    with open(scope_file_path, 'r', encoding='utf-8') as scope_file:
        for line in scope_file:
            entry = line.strip()
            if not entry:
                continue

            scope_paths.append(os.path.join(base_path, entry.replace('/', os.sep)))

    return scope_paths


def write_cppcheck_files_others(base_path, output_path):
    """Write non-CMSIS Library subdirectories into cppcheck-files-others.txt."""
    library_root = os.path.join(base_path, 'Library')
    excluded_dirs = {'CMSIS', 'StdDriver'}
    others_scoped_dirs = []

    if not os.path.isdir(library_root):
        with open(output_path, 'w', encoding='utf-8') as output_file:
            output_file.write('')
        return

    for entry_name in sorted(os.listdir(library_root)):
        entry_path = os.path.join(library_root, entry_name)

        if (not os.path.isdir(entry_path)) or (entry_name in excluded_dirs) or entry_name.startswith('_'):
            continue

        others_scoped_dirs.append(os.path.join('Library', entry_name).replace(os.sep, '/'))

    with open(output_path, 'w', encoding='utf-8') as output_file:
        if others_scoped_dirs:
            output_file.write('\n'.join(others_scoped_dirs) + '\n')
        else:
            output_file.write('')


def misra_rule_sort_key(rule_id):
    """Convert a MISRA-C rule id string into a sortable major/minor tuple."""
    rule_suffix = rule_id.removeprefix('misra-c2012-')
    major_minor = rule_suffix.split('.', 1)
    major = int(major_minor[0]) if len(major_minor) > 0 and major_minor[0].isdigit() else 0
    minor = int(major_minor[1]) if len(major_minor) > 1 and major_minor[1].isdigit() else 0
    return (major, minor)


def generic_issue_sort_key(issue_id):
    """Provide a stable sort key for CppCheck cppcheck issue identifiers."""
    return issue_id.lower()


def normalize_report_file_path(file_path):
    """Normalize a report path and provide a stable fallback for empty values."""
    if not file_path:
        return '(unknown file)'
    return os.path.normpath(file_path)


def format_summary_path(path, root_path=None):
    """Format report paths for summaries using a relative path when possible."""
    normalized_path = normalize_report_file_path(path)
    if normalized_path == '(unknown file)':
        return normalized_path

    if root_path:
        normalized_root = normalize_report_file_path(root_path)
        try:
            relative_path = os.path.relpath(normalized_path, normalized_root)
        except ValueError:
            relative_path = None
        else:
            if not relative_path.startswith('..'):
                return os.path.join(os.path.basename(normalized_root), relative_path)

    path_parts = normalized_path.split(os.sep)
    if len(path_parts) >= 3:
        return os.path.join(path_parts[-3], path_parts[-2], path_parts[-1])
    return normalized_path


def append_header(summary_lines, title, underline='='):
    """Append a titled section header with a separating blank line when needed."""
    if summary_lines and summary_lines[-1] != '':
        summary_lines.append('')

    summary_lines.append(title)
    summary_lines.append(underline * len(title))


def append_key_value(summary_lines, key, value, indent=0):
    """Append a formatted key/value line using consistent indentation."""
    summary_lines.append(f"{' ' * indent}{key}: {value}")


# Inline styles for the summary HTML. The same document is published on
# gh-pages and embedded in the failure mail body; Outlook drops <style>
# blocks and does not support grid/flex, so every element carries its
# own inline style and layout uses block/table only. The <style> block
# in the page head is a progressive enhancement for browsers.
EMAIL_STYLES = {
    'body': "margin:0;padding:24px;font-family:'Segoe UI',Arial,sans-serif;background:#f5f7fb;color:#1f2937;",
    'container': "max-width:1280px;margin:0 auto;background:#ffffff;border:1px solid #d0d7de;border-radius:10px;overflow:hidden;",
    'header': "padding:18px 22px;background:#0f172a;color:#f8fafc;font-size:24px;font-weight:700;",
    'content': "padding:20px;",
    'stage-section': "border:1px solid #d0d7de;border-radius:10px;overflow:hidden;background:#ffffff;margin:0 0 20px 0;",
    'stage-title': "margin:0;padding:14px 18px;background:#e2e8f0;color:#0f172a;font-size:22px;font-weight:700;",
    'stage-panel': "border-top:1px solid #d0d7de;padding:16px 18px;background:#ffffff;",
    'panel-title': "margin:0 0 12px 0;font-size:18px;font-weight:700;color:#0f172a;",
    'subsection-title': "margin:14px 0 8px 0;font-size:15px;font-weight:700;color:#1e293b;",
    'summary-line': "white-space:pre-wrap;word-break:break-word;line-height:1.55;font-family:Consolas,'Courier New',monospace;font-size:13px;",
    'summary-blank': "height:0.8em;font-size:13px;",
    'scope-list': "margin:0;padding-left:22px;line-height:1.6;font-size:13px;",
    'summary-section': "border:1px solid #d0d7de;border-radius:8px;padding:16px 18px;background:#ffffff;margin:0 0 20px 0;",
    'overview-section': "background:#f8fafc;",
    'section-title': "margin:0 0 12px 0;font-size:18px;font-weight:700;color:#0f172a;",
}

def style_attr(name, extra=''):
    return f' style="{EMAIL_STYLES[name]}{extra}"'


def render_summary_lines_html(lines):
    """Render plain-text summary lines as HTML blocks preserving indentation."""
    rendered_lines = []
    line_index = 0

    while line_index < len(lines):
        current_line = lines[line_index]
        next_line = lines[line_index + 1] if (line_index + 1) < len(lines) else ''

        if current_line and next_line and len(next_line) == len(current_line) and set(next_line) == {'-'}:
            rendered_lines.append(
                f'<div class="subsection-title"{style_attr("subsection-title")}>'
                f'{html.escape(current_line)}</div>'
            )
            line_index += 2
            continue

        if current_line:
            indent = len(current_line) - len(current_line.lstrip(' '))
            padding = f'padding-left:{indent * 7}px;' if indent else ''
            rendered_lines.append(
                f'<div class="summary-line"{style_attr("summary-line", padding)}>'
                f'{html.escape(current_line.strip())}</div>'
            )
        else:
            rendered_lines.append(f'<div class="summary-blank"{style_attr("summary-blank")}></div>')

        line_index += 1

    return '\n'.join(rendered_lines)


def parse_summary_sections(summary_lines):
    """Parse top-level summary sections from the plain-text summary output."""
    primary_section_titles = {
        'Overview',
        'Configuration issues',
        'MISRA-C Summary',
        'CppCheck Summary',
        'Additional notes',
    }
    sections = []
    current_section = None
    line_index = 0

    while line_index < len(summary_lines):
        current_line = summary_lines[line_index]
        next_line = summary_lines[line_index + 1] if (line_index + 1) < len(summary_lines) else ''

        if current_line and next_line and len(next_line) == len(current_line):
            underline_chars = set(next_line)

            if underline_chars == {'='}:
                line_index += 2
                continue

            if underline_chars == {'-'} and current_line in primary_section_titles:
                current_section = {
                    'title': current_line,
                    'lines': []
                }
                sections.append(current_section)
                line_index += 2
                continue

        if current_section is not None:
            current_section['lines'].append(current_line)

        line_index += 1

    return {section['title']: section['lines'] for section in sections}


def build_summary_section_html(title, lines, extra_class=''):
    """Build a card section for the HTML summary view."""
    section_class = 'summary-section'
    if extra_class:
        section_class = f'{section_class} {extra_class}'

    extra = EMAIL_STYLES['overview-section'] if extra_class == 'overview-section' else ''
    return (
        f'<section class="{section_class}"{style_attr("summary-section", extra)}>'
        f'<h2 class="section-title"{style_attr("section-title")}>{html.escape(title)}</h2>'
        f'{render_summary_lines_html(lines)}'
        f'</section>'
    )


def write_summary_html_from_text(summary_text, summary_html_path):
    """Write an HTML summary view from plain-text summary content."""
    summary_lines = summary_text.splitlines()
    sections = parse_summary_sections(summary_lines)

    overview_html = build_summary_section_html('Overview', sections.get('Overview', []), 'overview-section')

    secondary_sections_html = []
    if 'Configuration issues' in sections:
        secondary_sections_html.append(
            build_summary_section_html('Configuration issues', sections['Configuration issues'])
        )
    if 'Additional notes' in sections:
        secondary_sections_html.append(
            build_summary_section_html('Additional notes', sections['Additional notes'])
        )

    misra_html = build_summary_section_html('MISRA-C Summary', sections.get('MISRA-C Summary', []))
    cppcheck_html = build_summary_section_html(
        'CppCheck Summary',
        sections.get('CppCheck Summary', []),
    )

    html_content = f"""<!DOCTYPE html>
<html lang=\"en\">
<head>
    <meta charset=\"utf-8\">
    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">
    <title>Cppcheck Summary</title>
    <style>
        body {{
            margin: 0;
            padding: 24px;
            font-family: Consolas, 'Courier New', monospace;
            background: #f5f7fb;
            color: #1f2937;
        }}
        .container {{
            max-width: 1200px;
            margin: 0 auto;
            background: #ffffff;
            border: 1px solid #d0d7de;
            border-radius: 8px;
            box-shadow: 0 1px 3px rgba(31, 41, 55, 0.08);
            overflow: hidden;
        }}
        .header {{
            padding: 16px 20px;
            background: #0f172a;
            color: #f8fafc;
            font-size: 20px;
            font-weight: 700;
        }}
        .content {{
            padding: 20px;
            display: grid;
            gap: 20px;
        }}
        .section-title {{
            font-weight: 700;
            margin: 0 0 12px 0;
        }}
        .summary-section {{
            border: 1px solid #d0d7de;
            border-radius: 8px;
            padding: 16px 18px;
            background: #ffffff;
        }}
        .overview-section {{
            background: #f8fafc;
        }}
        .section-grid {{
            display: grid;
            grid-template-columns: repeat(2, minmax(0, 1fr));
            gap: 20px;
        }}
        .section-stack {{
            display: grid;
            gap: 20px;
        }}
        .section-title {{
            font-size: 18px;
            color: #0f172a;
        }}
        .subsection-title {{
            font-weight: 700;
            font-size: 16px;
            color: #1e293b;
            margin: 14px 0 8px 0;
        }}
        .summary-line {{
            white-space: pre-wrap;
            word-break: break-word;
            line-height: 1.5;
            font-size: 14px;
        }}
        .summary-blank {{
            height: 0.8em;
        }}
        @media (max-width: 900px) {{
            .section-grid {{
                grid-template-columns: 1fr;
            }}
        }}
    </style>
</head>
<body style="{EMAIL_STYLES['body']}">
    <div class=\"container\" style="{EMAIL_STYLES['container']}">
        <div class=\"header\" style="{EMAIL_STYLES['header']}">Cppcheck Summary</div>
        <div class=\"content\" style="{EMAIL_STYLES['content']}">
            {overview_html}
            {misra_html}
            {cppcheck_html}
            {' '.join(secondary_sections_html)}
        </div>
    </div>
</body>
</html>
"""

    with open(summary_html_path, 'w', encoding='utf-8') as summary_html_file:
        summary_html_file.write(html_content)


def write_summary_html_from_file(summary_path, summary_html_path):
    """Regenerate the HTML summary from the current plain-text summary file."""
    with open(summary_path, 'r', encoding='utf-8') as summary_file:
        write_summary_html_from_text(summary_file.read(), summary_html_path)


def format_scope_path(path, root_path=None):
    """Format a scope path for HTML display using BSP-relative POSIX style when possible."""
    normalized_path = normalize_report_file_path(path)
    if root_path:
        normalized_root = normalize_report_file_path(root_path)
        try:
            relative_path = os.path.relpath(normalized_path, normalized_root)
        except ValueError:
            relative_path = normalized_path
        else:
            if not relative_path.startswith('..'):
                return relative_path.replace(os.sep, '/')

    return normalized_path.replace(os.sep, '/')


def load_summary_sections_from_file(summary_path):
    """Load parsed top-level sections from a plain-text summary file."""
    if not summary_path or (not os.path.exists(summary_path)):
        return {}

    with open(summary_path, 'r', encoding='utf-8') as summary_file:
        return parse_summary_sections(summary_file.read().splitlines())


def combine_summary_section_lines(section_map, section_titles):
    """Combine selected top-level summary sections into a single renderable line list."""
    combined_lines = []

    for section_title in section_titles:
        section_lines = section_map.get(section_title, [])
        if not section_lines:
            continue

        if combined_lines:
            combined_lines.append('')

        combined_lines.append(section_title)
        combined_lines.append('-' * len(section_title))
        combined_lines.extend(section_lines)

    return combined_lines


def get_section_content_lines(section_map, section_title):
    """Return section content lines without repeating the section title heading."""
    section_lines = list(section_map.get(section_title, []))

    while section_lines and section_lines[0] == '':
        section_lines.pop(0)

    while section_lines and section_lines[-1] == '':
        section_lines.pop()

    return section_lines


def format_cppcheck_lines_for_html(lines):
    """Return CppCheck section lines for HTML rendering (pass-through)."""
    return list(lines)


def build_scope_list_html(scope_paths, root_path=None):
    """Build HTML list items for stage scope entries."""
    if not scope_paths:
        return f'<div class="summary-line"{style_attr("summary-line")}>No scope entries.</div>'

    scope_items = []
    for scope_path in scope_paths:
        scope_items.append(
            f'<li style="margin:2px 0;">{html.escape(format_scope_path(scope_path, root_path))}</li>'
        )

    return f'<ul class="scope-list"{style_attr("scope-list")}>{"".join(scope_items)}</ul>'


def capitalize_heading(text):
    """Capitalize the first character of an HTML heading label."""
    if not text:
        return ''

    if text.lower() == 'cppcheck':
        return 'CppCheck'

    if text.lower() == 'misra':
        return 'MISRA-C Add-on'

    return text[0].upper() + text[1:]


def build_stage_panel_html(title, body_html, extra_class=''):
    """Build a stage panel block for the HTML summary page."""
    panel_class = 'stage-panel'
    if extra_class:
        panel_class = f'{panel_class} {extra_class}'

    return (
        f'<section class="{panel_class}"{style_attr("stage-panel")}>'
        f'<h3 class="panel-title"{style_attr("panel-title")}>{html.escape(capitalize_heading(title))}</h3>'
        f'{body_html}'
        f'</section>'
    )


def build_stage_section_html(stage_result, root_path=None):
    """Build one stage section for the combined HTML summary page."""
    section_map = load_summary_sections_from_file(stage_result.get('summary_path'))

    scope_html = build_scope_list_html(stage_result.get('scope_paths', []), root_path)

    overview_lines = combine_summary_section_lines(section_map, ['Overview'])
    if overview_lines:
        scope_html = scope_html + render_summary_lines_html([''] + overview_lines)

    cppcheck_lines = [
        f"Status: {'Executed' if stage_result.get('executed') else 'Skipped'}",
        f"Return code: {stage_result.get('returncode', 0)}",
    ]
    if stage_result.get('skip_message'):
        cppcheck_lines.append(f"Note: {stage_result['skip_message']}")

    cppcheck_section_lines = format_cppcheck_lines_for_html(
        get_section_content_lines(section_map, 'CppCheck Summary')
    )
    additional_notes_lines = combine_summary_section_lines(section_map, ['Additional notes'])
    if cppcheck_section_lines or additional_notes_lines:
        cppcheck_lines.append('')
        cppcheck_lines.extend(cppcheck_section_lines)
        if additional_notes_lines:
            if cppcheck_section_lines:
                cppcheck_lines.append('')
            cppcheck_lines.extend(additional_notes_lines)

    misra_lines = combine_summary_section_lines(section_map, ['Configuration issues'])
    misra_summary_lines = get_section_content_lines(section_map, 'MISRA-C Summary')
    if misra_summary_lines:
        if misra_lines:
            misra_lines.append('')
        misra_lines.extend(misra_summary_lines)

    if not misra_lines:
        if stage_result.get('executed'):
            misra_lines = ['No MISRA-C summary data available.']
        else:
            misra_lines = ['Stage was not executed.']

    cppcheck_html = render_summary_lines_html(cppcheck_lines)
    misra_html = render_summary_lines_html(misra_lines)

    return (
        f'<section class="stage-section"{style_attr("stage-section")}>'
        f'<h2 class="stage-title"{style_attr("stage-title")}>'
        f'{html.escape(capitalize_heading(stage_result["stage_name"]))}</h2>'
        f'{build_stage_panel_html("scope", scope_html, "scope-panel")}'
        f'{build_stage_panel_html("cppcheck", cppcheck_html)}'
        f'{build_stage_panel_html("misra", misra_html)}'
        f'</section>'
    )


def extract_violation_files_from_overview(section_map):
    """Extract violation file paths from the Overview section lines."""
    overview_lines = section_map.get('Overview', [])
    violation_files = []
    in_violations = False

    for line in overview_lines:
        if line.startswith('Violations File:'):
            in_violations = True
            continue
        if in_violations:
            stripped = line.strip()
            if stripped.startswith('- '):
                violation_files.append(stripped[2:])
            else:
                in_violations = False

    return violation_files


def collect_all_violation_files(stage_results):
    """Collect all unique violation file paths across all stages."""
    all_files = []
    seen = set()

    for stage_result in stage_results:
        section_map = load_summary_sections_from_file(stage_result.get('summary_path'))
        for vf in extract_violation_files_from_overview(section_map):
            if vf not in seen:
                seen.add(vf)
                all_files.append(vf)

    return sorted(all_files, key=lambda p: p.lower())


def build_violations_file_scope_html(stage_results, root_path=None):
    """Build a section listing all violation file paths, formatted like a stage section."""
    all_violation_files = collect_all_violation_files(stage_results)

    if not all_violation_files:
        scope_html = f'<div class="summary-line"{style_attr("summary-line")}>No violation files.</div>'
    else:
        scope_items = ''.join(
            f'<li style="margin:2px 0;">{html.escape(vf)}</li>' for vf in all_violation_files
        )
        scope_html = f'<ul class="scope-list"{style_attr("scope-list")}>{scope_items}</ul>'

    return (
        f'<section class="stage-section"{style_attr("stage-section")}>'
        f'<h2 class="stage-title"{style_attr("stage-title")}>Violations File Scope</h2>'
        f'<section class="stage-panel scope-panel"{style_attr("stage-panel")}>{scope_html}</section>'
        f'</section>'
    )


def get_stage_status_label(stage_result):
    """Return a status label, CSS class, and icon for a stage result."""
    if not stage_result.get('executed'):
        return ('Not Executed', 'status-skipped', '&#x25CB;')
    if stage_result.get('returncode', 0) != 0:
        return ('Violations Found', 'status-fail', '&#x2716;')
    return ('Pass', 'status-pass', '&#x2714;')


def build_graph_section_html(stage_results):
    """Build a Graph section showing execution status of each stage.

    Table layout with a solid-color bar cell so the chart survives mail
    clients that drop <style> blocks (Outlook) as well as browsers.
    """
    bar_colors = {
        'status-pass': '#22c55e',
        'status-fail': '#ef4444',
        'status-skipped': '#9ca3af',
    }
    label_colors = {
        'status-pass': '#166534',
        'status-fail': '#991b1b',
        'status-skipped': '#6b7280',
    }
    bar_widths = {'status-pass': '100%', 'status-fail': '100%', 'status-skipped': '30%'}
    rows = []
    for stage_result in stage_results:
        label, css_class, icon = get_stage_status_label(stage_result)
        stage_name = capitalize_heading(stage_result['stage_name'])
        rows.append(
            f'<tr>'
            f'<td class="graph-stage-name" style="font-weight:600;font-size:14px;'
            f'padding:8px 12px 8px 0;white-space:nowrap;">{html.escape(stage_name)}</td>'
            f'<td style="width:100%;padding:8px 12px 8px 0;">'
            f'<table role="presentation" cellpadding="0" cellspacing="0" '
            f'style="width:100%;border-collapse:collapse;background:#f1f5f9;'
            f'border:1px solid #e2e8f0;border-radius:6px;"><tr>'
            f'<td class="graph-bar {css_class}" style="width:{bar_widths[css_class]};'
            f'height:22px;background:{bar_colors[css_class]};border-radius:6px;'
            f'font-size:0;line-height:0;">&nbsp;</td>'
            f'<td style="font-size:0;line-height:0;">&nbsp;</td>'
            f'</tr></table></td>'
            f'<td class="graph-icon {css_class}" style="font-size:18px;'
            f'color:{label_colors[css_class]};padding:8px 6px 8px 0;">{icon}</td>'
            f'<td class="graph-label {css_class}" style="font-size:13px;font-weight:600;'
            f'color:{label_colors[css_class]};white-space:nowrap;">{html.escape(label)}</td>'
            f'</tr>'
        )

    body_html = (
        '<table role="presentation" cellpadding="0" cellspacing="0" '
        'style="width:100%;border-collapse:collapse;">'
        + ''.join(rows)
        + '</table>'
    )
    return (
        f'<section class="stage-section"{style_attr("stage-section")}>'
        f'<h2 class="stage-title"{style_attr("stage-title")}>Graph</h2>'
        f'<section class="stage-panel"{style_attr("stage-panel")}>{body_html}</section>'
        f'</section>'
    )


def write_combined_summary_html(stage_results, summary_html_path, root_path=None):
    """Write the combined stage-based HTML summary page."""
    stage_sections_html = ''.join(
        build_stage_section_html(stage_result, root_path)
        for stage_result in stage_results
    )

    violations_file_scope_html = build_violations_file_scope_html(stage_results, root_path)
    graph_section_html = build_graph_section_html(stage_results)

    html_content = f"""<!DOCTYPE html>
<html lang=\"en\">
<head>
    <meta charset=\"utf-8\">
    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">
    <title>Cppcheck Summary</title>
    <style>
        body {{
            margin: 0;
            padding: 24px;
            font-family: Segoe UI, Arial, sans-serif;
            background: #f5f7fb;
            color: #1f2937;
        }}
        .container {{
            max-width: 1280px;
            margin: 0 auto;
            background: #ffffff;
            border: 1px solid #d0d7de;
            border-radius: 10px;
            box-shadow: 0 1px 3px rgba(31, 41, 55, 0.08);
            overflow: hidden;
        }}
        .header {{
            padding: 18px 22px;
            background: #0f172a;
            color: #f8fafc;
            font-size: 24px;
            font-weight: 700;
        }}
        .content {{
            padding: 20px;
            display: grid;
            gap: 20px;
        }}
        .stage-section {{
            border: 1px solid #d0d7de;
            border-radius: 10px;
            overflow: hidden;
            background: #ffffff;
        }}
        .stage-title {{
            margin: 0;
            padding: 14px 18px;
            background: #e2e8f0;
            color: #0f172a;
            font-size: 22px;
            font-weight: 700;
        }}
        .stage-grid {{
            display: grid;
            grid-template-columns: 1fr;
            gap: 0;
        }}
        .stage-panel {{
            border-top: 1px solid #d0d7de;
            padding: 16px 18px;
            min-height: auto;
            background: #ffffff;
        }}
        .scope-panel {{
            min-height: auto;
        }}
        .panel-title {{
            margin: 0 0 12px 0;
            font-size: 18px;
            font-weight: 700;
            color: #0f172a;
        }}
        .subsection-title {{
            margin: 14px 0 8px 0;
            font-size: 15px;
            font-weight: 700;
            color: #1e293b;
        }}
        .summary-line {{
            white-space: pre-wrap;
            word-break: break-word;
            line-height: 1.55;
            font-family: Consolas, 'Courier New', monospace;
            font-size: 13px;
        }}
        .summary-blank {{
            height: 0.8em;
        }}
        .scope-list {{
            margin: 0;
            padding-left: 22px;
            line-height: 1.6;
        }}
        .scope-list li {{
            margin: 2px 0;
        }}
        .graph-row {{
            display: flex;
            align-items: center;
            gap: 12px;
            padding: 8px 0;
        }}
        .graph-stage-name {{
            font-weight: 600;
            min-width: 80px;
            font-size: 14px;
        }}
        .graph-bar-track {{
            flex: 1;
            height: 22px;
            background: #f1f5f9;
            border-radius: 6px;
            overflow: hidden;
            border: 1px solid #e2e8f0;
        }}
        .graph-bar {{
            height: 100%;
            border-radius: 6px;
            transition: width 0.3s ease;
        }}
        .graph-bar.status-pass {{
            width: 100%;
            background: linear-gradient(90deg, #86efac, #22c55e);
        }}
        .graph-bar.status-fail {{
            width: 100%;
            background: linear-gradient(90deg, #fca5a5, #ef4444);
        }}
        .graph-bar.status-skipped {{
            width: 30%;
            background: linear-gradient(90deg, #e5e7eb, #9ca3af);
        }}
        .graph-icon {{
            font-size: 18px;
            min-width: 22px;
            text-align: center;
        }}
        .graph-icon.status-pass {{
            color: #16a34a;
        }}
        .graph-icon.status-fail {{
            color: #dc2626;
        }}
        .graph-icon.status-skipped {{
            color: #9ca3af;
        }}
        .graph-label {{
            font-size: 13px;
            font-weight: 600;
            min-width: 130px;
        }}
        .graph-label.status-pass {{
            color: #166534;
        }}
        .graph-label.status-fail {{
            color: #991b1b;
        }}
        .graph-label.status-skipped {{
            color: #6b7280;
        }}
        .status-pass {{
            background: #dcfce7;
            color: #166534;
        }}
        .status-fail {{
            background: #fee2e2;
            color: #991b1b;
        }}
        .status-skipped {{
            background: #f3f4f6;
            color: #6b7280;
        }}
        @media (max-width: 900px) {{
            .stage-grid {{
                grid-template-columns: 1fr;
            }}
            .stage-panel {{
                min-height: auto;
            }}
        }}
    </style>
</head>
<body style="{EMAIL_STYLES['body']}">
    <div class=\"container\" style="{EMAIL_STYLES['container']}">
        <div class=\"header\" style="{EMAIL_STYLES['header']}">Summary</div>
        <div class=\"content\" style="{EMAIL_STYLES['content']}">{graph_section_html}{violations_file_scope_html}{stage_sections_html}</div>
    </div>
</body>
</html>
"""

    with open(summary_html_path, 'w', encoding='utf-8') as summary_html_file:
        summary_html_file.write(html_content)


def write_stage_summary_html(stage_name, scope_paths, summary_path, summary_html_path, root_path=None, skip_message=''):
    """Write a single-stage HTML summary page using the stage-based layout."""
    stage_result = {
        'stage_name': stage_name,
        'scope_paths': scope_paths,
        'summary_path': summary_path,
        'executed': os.path.exists(summary_path),
        'returncode': 0,
        'skip_message': skip_message,
    }
    write_combined_summary_html([stage_result], summary_html_path, root_path)


def append_file_statistics(
    summary_lines,
    section_title,
    file_stats,
    root_path=None,
    issue_sort_key=None,
    issue_details=None,
    include_triggered_items=True,
    include_issue_messages=False,
):
    """Append per-file violation statistics to the summary output lines."""
    if not file_stats:
        return

    if issue_sort_key is None:
        issue_sort_key = generic_issue_sort_key

    append_header(summary_lines, section_title, '-')

    sorted_items = sorted(
        file_stats.items(),
        key=lambda item: (-item[1]['total'], item[0].lower())
    )

    for file_path, stats in sorted_items:
        summary_lines.append(f"- {format_summary_path(file_path, root_path)}")
        append_key_value(summary_lines, 'Violations', stats['total'], indent=2)
        append_key_value(summary_lines, 'Unique rules', len(stats['rules']), indent=2)

        if include_triggered_items:
            summary_lines.append('  Triggered items:')
            for issue_id in sorted(stats['rules'], key=issue_sort_key):
                summary_lines.append(f"    - {issue_id}: {stats['rules'][issue_id]}")

        if include_issue_messages:
            summary_lines.append('  Messages:')
            for issue_id in sorted(stats['rules'], key=issue_sort_key):
                detail = issue_details.get(issue_id, {}) if issue_details else {}
                message = detail.get('message', '')
                if message:
                    summary_lines.append(f"    - {issue_id}: {message}")
                else:
                    summary_lines.append(f"    - {issue_id}")

        summary_lines.append('')

    if summary_lines[-1] == '':
        summary_lines.pop()


def update_file_stats(file_stats, file_path, issue_id):
    """Track per-file counts for a given issue identifier."""
    normalized_path = normalize_report_file_path(file_path)

    if '*' in normalized_path or '?' in normalized_path:
        return

    if normalized_path not in file_stats:
        file_stats[normalized_path] = {
            'total': 0,
            'rules': Counter(),
        }

    file_stats[normalized_path]['total'] += 1
    file_stats[normalized_path]['rules'][issue_id] += 1


def append_issue_counts(summary_lines, section_title, issue_counts, issue_details, sort_key):
    """Append a grouped issue-count summary section."""
    append_header(summary_lines, section_title, '-')

    for issue_id in sorted(issue_counts.keys(), key=sort_key):
        detail = issue_details[issue_id]
        summary_lines.append(f"- {issue_id}")
        append_key_value(summary_lines, 'Severity', detail['severity'], indent=2)
        append_key_value(summary_lines, 'Count', issue_counts[issue_id], indent=2)
        if detail['message']:
            append_key_value(summary_lines, 'Message', detail['message'], indent=2)
        summary_lines.append('')

    if summary_lines[-1] == '':
        summary_lines.pop()


def append_summary_note(summary_path, note, summary_html_path=None):
    """Append a note to an existing or new cppcheck summary log and refresh HTML output."""
    with open(summary_path, 'a', encoding='utf-8') as summary_file:
        if os.path.getsize(summary_path) > 0:
            summary_file.write('\n')
        summary_file.write('Additional notes\n')
        summary_file.write('----------------\n')
        summary_file.write('- ' + note + '\n')

    if summary_html_path:
        write_summary_html_from_file(summary_path, summary_html_path)


def write_cppcheck_summary(report_path, summary_path, summary_html_path, root_path=None):
    """Parse the cppcheck XML report and write combined text and HTML summary reports."""
    summary_lines = [
        'Cppcheck Summary',
        '================',
    ]

    append_header(summary_lines, 'Overview', '-')
    append_key_value(summary_lines, 'Report source', format_summary_path(report_path, root_path))

    if not os.path.exists(report_path):
        summary_lines.append('Cppcheck XML report not found. Summary log was not generated.')
        with open(summary_path, 'w', encoding='utf-8') as summary_file:
            summary_text = '\n'.join(summary_lines) + '\n'
            summary_file.write(summary_text)
        write_summary_html_from_text(summary_text, summary_html_path)
        return

    try:
        report_tree = ET.parse(report_path)
    except ET.ParseError as exc:
        summary_lines.append(f'Failed to parse Cppcheck XML report: {exc}')
        with open(summary_path, 'w', encoding='utf-8') as summary_file:
            summary_text = '\n'.join(summary_lines) + '\n'
            summary_file.write(summary_text)
        write_summary_html_from_text(summary_text, summary_html_path)
        return

    misra_counts = Counter()
    misra_details = {}
    misra_file_stats = {}
    config_issue_counts = Counter()
    config_issue_details = {}
    cppcheck_counts = Counter()
    cppcheck_details = {}
    cppcheck_file_stats = {}

    for error in report_tree.findall('.//error'):
        error_id = error.get('id', '')
        if error_id == 'misra-config':
            config_message = error.get('msg') or error.get('verbose') or 'misra-config'
            config_issue_counts[config_message] += 1
            if config_message not in config_issue_details:
                config_issue_details[config_message] = {
                    'severity': error.get('severity', '-'),
                    'file': error.get('file0', '')
                }
            continue

        if not error_id.startswith('misra-c2012-'):
            if error_id in EXCLUDED_CPPCHECK_ISSUES:
                continue

            cppcheck_id = error_id if error_id else '(unknown id)'
            cppcheck_counts[cppcheck_id] += 1
            if cppcheck_id not in cppcheck_details:
                cppcheck_details[cppcheck_id] = {
                    'severity': error.get('severity', '-'),
                    'message': error.get('msg') or error.get('verbose') or ''
                }

            location = error.find('location')
            file_path = ''
            if location is not None:
                file_path = location.get('file', '')
            if not file_path:
                file_path = error.get('file', '')

            update_file_stats(cppcheck_file_stats, file_path, cppcheck_id)
            continue

        misra_counts[error_id] += 1
        if error_id not in misra_details:
            misra_details[error_id] = {
                'severity': error.get('severity', '-'),
                'message': error.get('msg') or error.get('verbose') or ''
            }

        location = error.find('location')
        file_path = ''
        if location is not None:
            file_path = location.get('file', '')
        if not file_path:
            file_path = error.get('file', '')

        update_file_stats(misra_file_stats, file_path, error_id)

    total_violations = sum(misra_counts.values())
    total_cppcheck_violations = sum(cppcheck_counts.values())
    append_key_value(summary_lines, 'Total MISRA-C violations', total_violations)
    append_key_value(summary_lines, 'Unique MISRA-C rules', len(misra_counts))
    append_key_value(summary_lines, 'Total CppCheck violations', total_cppcheck_violations)
    append_key_value(summary_lines, 'Unique CppCheck issue IDs', len(cppcheck_counts))
    append_key_value(summary_lines, 'MISRA-C configuration issues', sum(config_issue_counts.values()))

    all_violation_files = sorted(
        set(misra_file_stats.keys()) | set(cppcheck_file_stats.keys()),
        key=lambda p: p.lower(),
    )
    append_key_value(summary_lines, 'Violations File', len(all_violation_files))
    for vf_path in all_violation_files:
        summary_lines.append(f"  - {format_summary_path(vf_path, root_path)}")

    if config_issue_counts:
        append_header(summary_lines, 'Configuration issues', '-')
        for message, count in sorted(config_issue_counts.items(), key=lambda item: (-item[1], item[0])):
            detail = config_issue_details[message]
            summary_lines.append(f"- {message}")
            append_key_value(summary_lines, 'Severity', detail['severity'], indent=2)
            append_key_value(summary_lines, 'Count', count, indent=2)
            if detail['file']:
                append_key_value(
                    summary_lines,
                    'File',
                    format_summary_path(detail['file'], root_path),
                    indent=2,
                )
            summary_lines.append('')

        if summary_lines[-1] == '':
            summary_lines.pop()

    append_header(summary_lines, 'MISRA-C Summary', '-')
    if not misra_counts:
        summary_lines.append('No violations found in the XML report.')
    else:
        append_file_statistics(
            summary_lines,
            'MISRA-C Violations by file name',
            misra_file_stats,
            root_path,
            misra_rule_sort_key,
        )
        append_issue_counts(
            summary_lines,
            'Triggered MISRA-C rules',
            misra_counts,
            misra_details,
            misra_rule_sort_key,
        )

    append_header(summary_lines, 'CppCheck Summary', '-')
    if not cppcheck_counts:
        summary_lines.append('No violations found in the XML report.')
    else:
        append_file_statistics(
            summary_lines,
            'CppCheck Violations by file name',
            cppcheck_file_stats,
            root_path,
            generic_issue_sort_key,
            cppcheck_details,
            include_triggered_items=False,
            include_issue_messages=True,
        )

    summary_text = '\n'.join(summary_lines) + '\n'
    with open(summary_path, 'w', encoding='utf-8') as summary_file:
        summary_file.write(summary_text)
    write_summary_html_from_text(summary_text, summary_html_path)


def run_cppcheck_phase(
    phase_name,
    scope_file_path,
    bsp_abs_path,
    include_dirs,
    cppcheck_output_abs_path,
    username,
):
    """Run one cppcheck stage for the given scope file and return execution metadata."""
    phase_suffix = phase_name.lower().replace(' ', '-')
    cppcheck_report_abs_path = os.path.join(cppcheck_output_abs_path, f'cppcheck-report-{phase_suffix}.txt')
    cppcheck_checkers_log_abs_path = os.path.join(cppcheck_output_abs_path, f'cppcheck-checkers-{phase_suffix}.log')
    cppcheck_log_abs_path = os.path.join(cppcheck_output_abs_path, f'code-analysis-summary-{phase_suffix}.log')
    cppcheck_html_summary_abs_path = os.path.join(cppcheck_output_abs_path, f'code-analysis-summary-{phase_suffix}.html')

    legacy_cppcheck_report_abs_path = os.path.join(cppcheck_output_abs_path, 'cppcheck-report.txt')
    legacy_cppcheck_checkers_log_abs_path = os.path.join(cppcheck_output_abs_path, 'cppcheck-checkers.log')
    legacy_cppcheck_log_abs_path = os.path.join(cppcheck_output_abs_path, 'code-analysis-summary.log')
    legacy_cppcheck_html_summary_abs_path = os.path.join(cppcheck_output_abs_path, 'code-analysis-summary.html')

    scope_paths = collect_scope_paths(bsp_abs_path, scope_file_path)

    log(f'[{phase_name}] Scope file -> {scope_file_path}')

    if not os.path.exists(scope_file_path):
        skip_message = f'[{phase_name}] Scope file not found. Skip stage.'
        log(skip_message)
        return {
            'stage_name': phase_name,
            'returncode': 0,
            'executed': False,
            'skip_message': skip_message,
            'scope_paths': scope_paths,
            'summary_path': cppcheck_log_abs_path,
            'summary_html_path': cppcheck_html_summary_abs_path,
        }

    if not scope_paths:
        skip_message = f'[{phase_name}] Scope file is empty. Skip stage.'
        log(skip_message)
        return {
            'stage_name': phase_name,
            'returncode': 0,
            'executed': False,
            'skip_message': skip_message,
            'scope_paths': scope_paths,
            'summary_path': cppcheck_log_abs_path,
            'summary_html_path': cppcheck_html_summary_abs_path,
        }

    cppcheck_binary = find_cppcheck_binary()
    if cppcheck_binary is None:
        skip_message = (
            f'[{phase_name}] cppcheck executable not found in PATH. '
            'Install cppcheck (e.g. apt-get install cppcheck) or set CPPCHECK.'
        )
        log(skip_message)
        return {
            'stage_name': phase_name,
            'returncode': 2,
            'executed': False,
            'skip_message': skip_message,
            'scope_paths': scope_paths,
            'summary_path': cppcheck_log_abs_path,
            'summary_html_path': cppcheck_html_summary_abs_path,
        }

    addon_config_path = write_misra_addon_config(cppcheck_output_abs_path)
    if addon_config_path is None:
        skip_message = (
            f'[{phase_name}] MISRA addon (misra.py) not found. '
            'Install the cppcheck package addons or set CPPCHECK_MISRA_ADDON.'
        )
        log(skip_message)
        return {
            'stage_name': phase_name,
            'returncode': 2,
            'executed': False,
            'skip_message': skip_message,
            'scope_paths': scope_paths,
            'summary_path': cppcheck_log_abs_path,
            'summary_html_path': cppcheck_html_summary_abs_path,
        }

    jobs = os.environ.get('CODE_ANALYSIS_JOBS') or str(os.cpu_count() or 2)
    cppcheck_cmd = [
        cppcheck_binary,
        '--include=' + os.path.join(CPPCHECK_ABS_PATH, 'cppcheck_cmsis_intrinsics.h'),
        '--enable=warning,style,performance,portability,information',
        '--suppressions-list=' + os.path.join(CPPCHECK_ABS_PATH, 'suppressions.txt'),
        '--inconclusive',
        '--inline-suppr',
        '--error-exitcode=1',
        '--std=c99',
        '--addon=' + addon_config_path,
        '--addon-python=' + sys.executable,
        '-j', jobs,
        '--max-configs=1',
        '--output-file=' + cppcheck_report_abs_path,
        '--xml',
        '--xml-version=2',
        '--check-level=exhaustive',
        '--checkers-report=' + cppcheck_checkers_log_abs_path,
    ] + detect_core_config(bsp_abs_path)[1]

    for inc in include_dirs:
        cppcheck_cmd.extend(['-I', inc])

    for scope_path in scope_paths:
        log(f'[{phase_name}] {scope_path}')
        cppcheck_cmd.extend([scope_path])

    log(cppcheck_cmd)
    log(' ')

    result_cppcheck_cmd = run_cppcheck(cppcheck_cmd)

    # Clean up leftover .dump/.ctu-info files produced by addon execution
    # (may remain when the addon crashes or when multi-threaded cleanup is
    # incomplete). They are generated next to the analyzed sources and must
    # not pollute the checkout.
    for scope_path in scope_paths:
        if os.path.isfile(scope_path):
            for pattern in ('.dump', '.ctu-info', '.*.dump', '.*.ctu-info'):
                for leftover_path in glob.glob(scope_path + pattern):
                    os.remove(leftover_path)
        elif os.path.isdir(scope_path):
            for pattern in ('*.dump', '*.ctu-info'):
                for leftover_file in glob.glob(
                    os.path.join(scope_path, '**', pattern), recursive=True
                ):
                    os.remove(leftover_file)

    write_cppcheck_summary(
        cppcheck_report_abs_path,
        cppcheck_log_abs_path,
        cppcheck_html_summary_abs_path,
        bsp_abs_path,
    )
    write_stage_summary_html(
        phase_name,
        scope_paths,
        cppcheck_log_abs_path,
        cppcheck_html_summary_abs_path,
        bsp_abs_path,
    )
    log(f'[{phase_name}] Generated summary log: ' + cppcheck_log_abs_path)

    if os.path.exists(cppcheck_report_abs_path):
        shutil.copyfile(cppcheck_report_abs_path, legacy_cppcheck_report_abs_path)
    if os.path.exists(cppcheck_checkers_log_abs_path):
        shutil.copyfile(cppcheck_checkers_log_abs_path, legacy_cppcheck_checkers_log_abs_path)
    if os.path.exists(cppcheck_log_abs_path):
        shutil.copyfile(cppcheck_log_abs_path, legacy_cppcheck_log_abs_path)
    if os.path.exists(cppcheck_html_summary_abs_path):
        shutil.copyfile(cppcheck_html_summary_abs_path, legacy_cppcheck_html_summary_abs_path)

    if result_cppcheck_cmd.returncode != 0:
        log(f'[{phase_name}] Cppcheck exited with code {result_cppcheck_cmd.returncode}')

        if not username.startswith('sasms00jenkins'):
            cppcheck_output_html_abs_path = os.path.join(cppcheck_output_abs_path, f'cppcheck_html_{phase_suffix}')
            htmlreport_binary = shutil.which('cppcheck-htmlreport')
            bundled_htmlreport = os.path.join(
                CPPCHECK_ABS_PATH, 'cppcheck', 'cppcheck-htmlreport'
            )
            if not htmlreport_binary and os.path.isfile(bundled_htmlreport):
                # Bundled copy is a Python script without an extension,
                # which Windows cannot execute directly.
                htmlreport_binary = bundled_htmlreport
                htmlreport_cmd_prefix = [sys.executable]
            else:
                htmlreport_cmd_prefix = []
            if htmlreport_binary:
                htmlreport_cmd = htmlreport_cmd_prefix + [
                    htmlreport_binary,
                    '--file=' + cppcheck_report_abs_path,
                    '--report-dir=' + cppcheck_output_html_abs_path,
                    '--title=CppCheck-MISRA-C Report'
                ]
                log(htmlreport_cmd)
                subprocess.run(htmlreport_cmd, check=False,
                               stdout=subprocess.DEVNULL if QUIET else None,
                               stderr=subprocess.DEVNULL if QUIET else None)
            else:
                log(f'[{phase_name}] cppcheck-htmlreport not found; skip HTML report.')

            parent_dirname = os.path.dirname(cppcheck_output_abs_path)
            base_dirname = os.path.basename(cppcheck_output_abs_path)
            timestamp = datetime.now().strftime('%Y%m%d%H%M')

            zip_path = os.path.join(parent_dirname, f'code-analysis-report_{timestamp}')
            shutil.make_archive(zip_path, 'zip', root_dir=parent_dirname, base_dir=base_dirname)
    else:
        log(f'[{phase_name}] Cppcheck completed successfully.')

    return {
        'stage_name': phase_name,
        'returncode': result_cppcheck_cmd.returncode,
        'executed': True,
        'skip_message': '',
        'scope_paths': scope_paths,
        'summary_path': cppcheck_log_abs_path,
        'summary_html_path': cppcheck_html_summary_abs_path,
    }

def write_mail_violations_html(stage_results, mail_html_path, root_path):
    """Write a plain mail body listing violating files and messages only.

    The styled summary HTML renders poorly in mail clients, so the mail
    body is just, per stage and file, each distinct message with the
    lines it occurs on. Grouping identical messages keeps the mail
    small when one rule fires hundreds of times in a file.
    """
    import html as html_module
    from collections import OrderedDict

    sections = []
    for stage_result in stage_results:
        stage_name = stage_result['stage_name']
        report_path = os.path.join(
            os.path.dirname(mail_html_path),
            f'cppcheck-report-{stage_name}.txt',
        )
        grouped = OrderedDict()
        total = 0
        if stage_result.get('executed') and os.path.exists(report_path):
            try:
                tree = ET.parse(report_path)
            except ET.ParseError:
                tree = None
            if tree is not None:
                for error in tree.getroot().iter('error'):
                    issue_id = error.get('id', '')
                    if issue_id in EXCLUDED_CPPCHECK_ISSUES:
                        continue
                    location = error.find('location')
                    file_path = '(unknown file)'
                    line_no = ''
                    if location is not None:
                        file_path = location.get('file') or file_path
                        line_no = location.get('line') or ''
                    if os.path.isabs(file_path):
                        file_path = os.path.relpath(file_path, root_path)
                    file_path = file_path.replace(os.sep, '/')
                    message = error.get('msg') or error.get('verbose') or ''
                    key = (file_path, issue_id, message)
                    grouped.setdefault(key, []).append(line_no)
                    total += 1
        lines = [
            f'<h3 style="margin:16px 0 8px;font-family:Arial,sans-serif;">'
            f'{stage_name}: {total} violations</h3>'
        ]
        if not grouped:
            lines.append(
                '<p style="font-family:Arial,sans-serif;">No violations.</p>'
            )
        current_file = None
        for (file_path, issue_id, message), line_nos in grouped.items():
            if file_path != current_file:
                current_file = file_path
                lines.append(
                    '<p style="margin:12px 0 4px;font-family:Consolas,'
                    'monospace;font-weight:bold;">'
                    + html_module.escape(file_path) + '</p>'
                )
            shown = ', '.join(n for n in line_nos if n)
            suffix = f' (lines {shown})' if shown else ''
            if len(line_nos) > 1:
                suffix += f' x{len(line_nos)}'
            lines.append(
                '<p style="margin:0 0 2px 16px;font-family:Consolas,'
                'monospace;font-size:13px;">'
                + html_module.escape(f'[{issue_id}] {message}{suffix}')
                + '</p>'
            )
        sections.append('\n'.join(lines))
    document = (
        '<!DOCTYPE html><html><head><meta charset="utf-8"></head><body>'
        + '\n'.join(sections)
        + '</body></html>'
    )
    with open(mail_html_path, 'w', encoding='utf-8') as mail_file:
        mail_file.write(document)



def main():
    """Run the code analysis workflow and return the cppcheck process exit code."""
    def remove_stale_summary_outputs(output_path):
        stale_file_names = [
            'cppcheck-summary.log',
            'cppcheck-summary.html',
            'cppcheck-summary-stage1.log',
            'cppcheck-summary-stage1.html',
            'cppcheck-summary-stage2.log',
            'cppcheck-summary-stage2.html',
        ]

        for stale_file_name in stale_file_names:
            stale_file_path = os.path.join(output_path, stale_file_name)
            if os.path.exists(stale_file_path):
                os.remove(stale_file_path)

    username = os.environ.get('USER') or os.environ.get('USERNAME', '')
    log('User-> ' + username, flush=True)

    if len(sys.argv) < 2:
        print('[ERROR] BSP path argument is required.')
        return 1

    bsp_abs_path = os.path.abspath(sys.argv[1])

    log('BSP Path-> ' + bsp_abs_path)

    if not os.path.exists(bsp_abs_path):
        print(f"[ERROR] BSP path does not exist: {bsp_abs_path}")
        return 1

    if not os.path.isdir(bsp_abs_path):
        print(f"[ERROR] BSP path is not a directory: {bsp_abs_path}")
        return 1

    cppcheck_output_abs_path = os.path.join(bsp_abs_path, 'output')
    os.makedirs(cppcheck_output_abs_path, exist_ok=True)
    remove_stale_summary_outputs(cppcheck_output_abs_path)
    cppcheck_log_abs_path = os.path.join(cppcheck_output_abs_path, 'code-analysis-summary.log')
    cppcheck_html_summary_abs_path = os.path.join(cppcheck_output_abs_path, 'code-analysis-summary.html')
    # CODE_ANALYSIS_SCOPE_FILE overrides the stage1 scope (used for smoke
    # tests with a single source file); CODE_ANALYSIS_STAGE selects
    # stage1, stage2, or both (default).
    cppcheck_files_abs_path = os.environ.get('CODE_ANALYSIS_SCOPE_FILE') or os.path.join(
        CPPCHECK_ABS_PATH, 'cppcheck-files.txt'
    )
    # The generated stage2 scope file goes to the output directory so a CI
    # run never dirties the checkout.
    cppcheck_files_others_abs_path = os.path.join(
        cppcheck_output_abs_path, 'cppcheck-files-others.txt'
    )

    write_cppcheck_files_others(bsp_abs_path, cppcheck_files_others_abs_path)
    log('Auto-generated scope file -> ' + cppcheck_files_others_abs_path)

    log('Scanning for include directories in the following subdirectories:')
    for include_dir in INCLUDE_SCAN_SUBDIRS:
        log(os.path.join(bsp_abs_path, include_dir))

    include_dirs = collect_include_dirs(bsp_abs_path, INCLUDE_SCAN_SUBDIRS)
    for scope_file_path in (cppcheck_files_abs_path, cppcheck_files_others_abs_path):
        include_dirs = sorted(
            set(include_dirs).union(
                collect_include_dirs_from_scope_file(bsp_abs_path, scope_file_path)
            )
        )

    log('Scanning for include directories completed.')
    log(' ')
    log('Found the following include directories:')
    for include_dir in include_dirs:
        log(include_dir)
    log(' ')

    stage_selection = os.environ.get('CODE_ANALYSIS_STAGE', 'both').lower()

    def skipped_stage(stage_name, scope_file_path):
        skip_message = f'[{stage_name}] Skip stage (CODE_ANALYSIS_STAGE={stage_selection}).'
        log(skip_message)
        return {
            'stage_name': stage_name,
            'returncode': 0,
            'executed': False,
            'skip_message': skip_message,
            'scope_paths': collect_scope_paths(bsp_abs_path, scope_file_path),
            'summary_path': os.path.join(
                cppcheck_output_abs_path, f'code-analysis-summary-{stage_name}.log'
            ),
            'summary_html_path': os.path.join(
                cppcheck_output_abs_path, f'code-analysis-summary-{stage_name}.html'
            ),
        }

    if stage_selection in ('both', 'stage1'):
        stage1_result = run_cppcheck_phase(
            'stage1',
            cppcheck_files_abs_path,
            bsp_abs_path,
            include_dirs,
            cppcheck_output_abs_path,
            username,
        )
    else:
        stage1_result = skipped_stage('stage1', cppcheck_files_abs_path)

    if stage_selection in ('both', 'stage2'):
        stage2_result = run_cppcheck_phase(
            'stage2',
            cppcheck_files_others_abs_path,
            bsp_abs_path,
            include_dirs,
            cppcheck_output_abs_path,
            username,
        )
    else:
        stage2_result = skipped_stage('stage2', cppcheck_files_others_abs_path)

    if not stage2_result['executed']:
        append_summary_note(cppcheck_log_abs_path, stage2_result['skip_message'])

    write_combined_summary_html(
        [stage1_result, stage2_result],
        cppcheck_html_summary_abs_path,
        bsp_abs_path,
    )
    write_mail_violations_html(
        [stage1_result, stage2_result],
        os.path.join(cppcheck_output_abs_path, 'mail-violations.html'),
        bsp_abs_path,
    )

    return stage1_result['returncode'] or stage2_result['returncode']


if __name__ == '__main__':
    sys.exit(main())

