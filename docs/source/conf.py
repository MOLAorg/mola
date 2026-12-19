# -*- coding: utf-8 -*-
#
# Configuration file for the Sphinx documentation builder.
#
# This file does only contain a selection of the most common options. For a
# full list see the documentation:
# http://www.sphinx-doc.org/en/master/config

# -- Path setup --------------------------------------------------------------

from datetime import datetime
import os
import re
import shutil
import filecmp
import io
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.abspath('_ext'))

# sys.path.insert(1, os.path.abspath('/PATH/TO/doxyrest_b/doxyrest/sphinx'))
# JLBC: Must be added to PYTHONPATH manually by the caller.


# -- Project information -----------------------------------------------------

project = u'MOLA'
copyright = u'{year} The MOLA Authors.'.format(year=datetime.now().year)

xmlTree = ET.parse('../../mola/package.xml')
MOLA_VERSION = xmlTree.findtext('version')

# The short X.Y version
version = f'v{MOLA_VERSION}'
# The full version, including alpha/beta/rc tags
release = f'v{MOLA_VERSION}'

# -- General configuration ---------------------------------------------------

# If your documentation needs a minimal Sphinx version, state it here.
#
# needs_sphinx = '1.0'

# Add any Sphinx extension module names here, as strings. They can be
# extensions coming with Sphinx (named 'sphinx.ext.*') or your custom
# ones.
extensions = [
    'sphinx.ext.mathjax',
    'sphinx.ext.ifconfig',
    'sphinx.ext.mathjax',
    'sphinx_design',
    'sphinx_copybutton',
    #    'sphinx.ext.autosectionlabel',
    'sphinxcontrib.bibtex',
    'sphinxcontrib.mermaid',
]

# sphinxcontrib-mermaid options
mermaid_version = '11.4.0'
mermaid_output_format = 'raw'  # render via JS in the browser; keeps diagrams vector and diffable.

extensions += ['doxyrest', 'cpplexer']
extensions += ['sphinx_sitemap', 'sphinxext.opengraph']
extensions += ['sphinx_reredirects']

# Pages that were merged into others or renamed: keep their old URLs working.
# The template keeps the target's own #section, where the default one would
# append the incoming #fragment to it.
redirect_html_template_file = '_templates/redirect.html'
redirects = {
    "concept-mola-architecture": "mola_architecture.html",
    "concept-module-directories-paths": "mola_architecture.html#how-mola-finds-its-modules",
    "concept-simulation-real-time": "mola_architecture.html#time-datasets-and-live-sensors",
    "concept-state-vector": "mola_architecture.html",
    "module-mola-yaml": "concept-slam-configuration-file.html",
    "tutorial-mola-main-cli-tools": "module-mola-launcher.html",
    "mola_mapper_ros2_node": "mola_mapper.html#running-from-a-rosbag2-with-mola-cli",
    "mp2p_icp_applications": "map-tools.html",
    # Removed pages that search engines still list:
    "mola_mapper_3d": "mola_mapper.html",
    "mola_mapper3d_ros2_node": "mola_mapper.html#live-slam-on-ros-2-topics",
    "demo-kitti-lidar-slam": "datasets/kitti.html",
    "demo-rawlog-velodyne-slam": "datasets/rawlog.html",
    "demo-pose-graph-g2o-file": "tutorials.html",
}

# --- Findability -----------------------------------------------------------
# Canonical URL of the published site. Sphinx emits <link rel="canonical">
# from this, which consolidates ranking signals onto one address, and
# sphinx-sitemap needs it to build absolute URLs.
html_baseurl = 'https://docs.mola-slam.org/latest/'

# The site is published as a single 'latest/' directory, with no per-language
# or per-version subdirectories, so the default '{lang}{version}{link}'
# scheme would emit URLs that do not exist.
sitemap_url_scheme = '{link}'
# The home page is listed by _home_page_url() under its canonical URL.
sitemap_excludes = ['index.html']

# OpenGraph tags, so a link to these pages in chat or on social media shows
# the page title, its own summary and a 1200x630 preview card. Every page uses
# the site card unless it names its own with an ":og:image:" field at its top
# (the MOLA cloud landing pages do). Cards live in _static/social/, all 1200x630.
ogp_site_url = html_baseurl
ogp_site_name = 'MOLA documentation'
ogp_description_length = 200
ogp_image = '_static/social/mola-docs.jpg'
ogp_image_alt = 'MOLA: LiDAR odometry, SLAM and localization'
ogp_custom_meta_tags = [
    '<meta property="og:image:width" content="1200" />',
    '<meta property="og:image:height" content="630" />',
    '<meta name="twitter:card" content="summary_large_image" />',
]

bibtex_bibfiles = ['refs.bib']

# Show build time
html_last_updated_fmt = '%H:%M, %b %d, %Y'

# For edit on github:
html_context = {
    'display_github': True,
    'github_user': 'MOLAorg',
    'github_repo': 'mola',
    'github_version': 'develop/docs/source/'
}

# Add any paths that contain templates here, relative to this directory.
templates_path = ['_templates']

# The suffix(es) of source filenames.
# You can specify multiple suffix as a list of string:
#
# source_suffix = ['.rst', '.md']
source_suffix = '.rst'

# The master toctree document.
master_doc = 'index'

# The language for content autogenerated by Sphinx. Refer to documentation
# for a list of supported languages.
#
# This is also used if you do content translation via gettext catalogs.
# Usually you set "language" from the command line for these cases.
language = 'en'

# List of patterns, relative to source directory, that match files and
# directories to ignore when looking for source files.
# This pattern also affects html_static_path and html_extra_path.
exclude_patterns = [u'_build', 'Thumbs.db', '.DS_Store']

# The name of the Pygments (syntax highlighting) style to use.
pygments_style = None


# -- Options for HTML output -------------------------------------------------

# The theme to use for HTML and HTML Help pages.  See the documentation for
# a list of builtin themes.
#
# html_theme = 'alabaster'
html_theme = "furo"

# Page titles read "<page> - MOLA", without the version: a title that changes
# on every release is a new title for search engines each time, and a short
# suffix leaves room for the page's own words in search results. A page can
# set its title for search results with an ":html_title:" field at its top
# (see _templates/page.html).
html_title = 'MOLA'

html_logo = 'imgs/mola-slam-logo.png'

# Theme options are theme-specific and customize the look and feel of a theme
# further.  For a list of options available for each theme, see the
# documentation.
#
html_theme_options = {
    "sidebar_hide_name": True,
    "navigation_with_keys": True,
    "top_of_page_buttons": ["view", "edit"],
    "source_repository": "https://github.com/MOLAorg/mola/",
    "source_branch": "develop",
    "source_directory": "docs/source/",
    "light_css_variables": {
        "color-brand-primary": "#0550ae",
        "color-brand-content": "#0550ae",
        "font-stack": "Inter, system-ui, -apple-system, Segoe UI, Roboto, Helvetica, Arial, sans-serif",
    },
    "dark_css_variables": {
        "color-brand-primary": "#58a6ff",
        "color-brand-content": "#58a6ff",
    },
    "footer_icons": [
        {
            "name": "GitHub",
            "url": "https://github.com/MOLAorg/mola",
            "html": '<svg stroke="currentColor" fill="currentColor" stroke-width="0" viewBox="0 0 16 16"><path fill-rule="evenodd" d="M8 0C3.58 0 0 3.58 0 8c0 3.54 2.29 6.53 5.47 7.59.4.07.55-.17.55-.38 0-.19-.01-.82-.01-1.49-2.01.37-2.53-.49-2.69-.94-.09-.23-.48-.94-.82-1.13-.28-.15-.68-.52-.01-.53.63-.01 1.08.58 1.23.82.72 1.21 1.87.87 2.33.66.07-.52.28-.87.51-1.07-1.78-.2-3.64-.89-3.64-3.95 0-.87.31-1.59.82-2.15-.08-.2-.36-1.02.08-2.12 0 0 .67-.21 2.2.82.64-.18 1.32-.27 2-.27.68 0 1.36.09 2 .27 1.53-1.04 2.2-.82 2.2-.82.44 1.1.16 1.92.08 2.12.51.56.82 1.27.82 2.15 0 3.07-1.87 3.75-3.65 3.95.29.25.54.73.54 1.48 0 1.07-.01 1.93-.01 2.2 0 .21.15.46.55.38A8.013 8.013 0 0016 8c0-4.42-3.58-8-8-8z"></path></svg>',
            "class": "",
        },
    ],
}

# Add any paths that contain custom static files (such as style sheets) here,
# relative to this directory. They are copied after the builtin static files,
# so a file named "default.css" will overwrite the builtin "default.css".
html_static_path = [
    '_static',
]

# Custom JS/CSS for the MOLA ROS 2 cookbook parameter editor.
html_js_files = [
    'js/mola_cookbook.js',
]
html_css_files = [
    'css/mola_cookbook.css',
    'css/mola_landing.css',
    'css/mola_solutions.css',
    'css/mola_pricing.css',
    'css/mola_cloud.css',
]

# Custom sidebar templates, must be a dictionary that maps document names
# to template names.
#
# The default sidebars (for documents that don't match any pattern) are
# defined by theme itself.  Builtin themes are using these templates by
# default: ``['localtoc.html', 'relations.html', 'sourcelink.html',
# 'searchbox.html']``.
#
# html_sidebars = {}


# -- Options for HTMLHelp output ---------------------------------------------

# Output file base name for HTML help builder.
htmlhelp_basename = 'MOLAdoc'


# -- Options for LaTeX output ------------------------------------------------

latex_elements = {
    # The paper size ('letterpaper' or 'a4paper').
    #
    # 'papersize': 'letterpaper',

    # The font size ('10pt', '11pt' or '12pt').
    #
    # 'pointsize': '10pt',

    # Additional stuff for the LaTeX preamble.
    #
    # 'preamble': '',

    # Latex figure (float) alignment
    #
    # 'figure_align': 'htbp',
}

# Grouping the document tree into LaTeX files. List of tuples
# (source start file, target name, title,
#  author, documentclass [howto, manual, or own class]).
latex_documents = [
    (master_doc, 'MOLA.tex', u'MOLA Documentation',
     u'The MOLA Authors.', 'manual'),
]


# -- Options for manual page output ------------------------------------------

# One entry per manual page. List of tuples
# (source start file, name, description, authors, manual section).
man_pages = [
    (master_doc, 'mola', u'MOLA Documentation',
     [u'The MOLA Authors.'], 1)
]

# -- Options for Texinfo output ----------------------------------------------

# Grouping the document tree into Texinfo files. List of tuples
# (source start file, target name, title, author,
#  dir menu entry, description, category)
texinfo_documents = [
    (master_doc, 'MOLA', u'MOLA Documentation',
     u'The MOLA Authors.', 'MOLA', 'One line description of project.',
     'Miscellaneous'),
]


# -- Options for Epub output -------------------------------------------------

# Bibliographic Dublin Core info.
epub_title = project

# The unique identifier of the text. This can be a ISBN number
# or the project homepage.
#
# epub_identifier = ''

# A unique identification for the text.
#
# epub_uid = ''

# A list of files that should not be packed into the epub file.
epub_exclude_files = ['search.html']


# -- Extension configuration -------------------------------------------------

PROJECT_CHANGELOGS = {
    "mola_bridge_ros2": "../../mola_bridge_ros2/CHANGELOG.rst",
    "mola_kernel": "../../mola_kernel/CHANGELOG.rst",
    "mola_lidar_odometry": "../../../mola_lidar_odometry/CHANGELOG.rst",
    "mola_metric_maps": "../../mola_metric_maps/CHANGELOG.rst",
    "mola_state_estimation_simple": "../../../mola_state_estimation/mola_state_estimation_simple/CHANGELOG.rst",
    "mola_state_estimation_smoother": "../../../mola_state_estimation/mola_state_estimation_smoother/CHANGELOG.rst",
    "mola_viz": "../../mola_viz/CHANGELOG.rst",
    "mp2p_icp_core": "../../../mp2p_icp/mp2p_icp_core/CHANGELOG.rst",
    "mp2p_icp_viz": "../../../mp2p_icp/mp2p_icp_viz/CHANGELOG.rst",
}


def _demote_headings_to_rubrics(text: str) -> str:
    lines = text.splitlines()
    out = []
    i = 0
    # common reST underline chars
    underline_re = re.compile(r'^[=\-~^"+`#*]{3,}\s*$')
    while i < len(lines):
        # Title with an overline, as in the first line of catkin changelogs:
        if (
            i + 2 < len(lines)
            and underline_re.match(lines[i])
            and lines[i + 1].strip()
            and underline_re.match(lines[i + 2])
        ):
            out.append(f'.. rubric:: {lines[i + 1].strip()}')
            out.append('')
            i += 3
        elif i + 1 < len(lines) and underline_re.match(lines[i + 1]) and lines[i].strip():
            title = lines[i].strip()
            # replace any "Title\n------" with a rubric
            out.append(f'.. rubric:: {title}')
            out.append('')  # blank line after directives
            i += 2
        else:
            out.append(lines[i])
            i += 1
    return "\n".join(out) + "\n"


# `#62 <url>`_ defines a named target "#62": the same issue number appears in
# several changelogs included into one page, so make those links anonymous.
_NAMED_LINK_RE = re.compile(r'(`[^`<]+<[^`>]+>`)_(?!_)')


def _anonymous_links(text: str) -> str:
    return _NAMED_LINK_RE.sub(r'\1__', text)


def build_tab_friendly_changelogs(app):
    gen_dir = os.path.join(app.srcdir, "_generated_changelogs")
    os.makedirs(gen_dir, exist_ok=True)
    for label, relpath in PROJECT_CHANGELOGS.items():
        src = os.path.normpath(os.path.join(app.srcdir, relpath))
        with io.open(src, "r", encoding="utf-8") as f:
            text = f.read()
        processed = _anonymous_links(_demote_headings_to_rubrics(text))
        dst = os.path.join(gen_dir, f"{label}.rst")
        with io.open(dst, "w", encoding="utf-8") as f:
            f.write(processed)


# Pages included from other repositories refer to their own images as
# "imgs/<name>", which resolves against this source tree: copy them here.
EXTERNAL_IMAGE_DIRS = [
    "../../../mola_lidar_odometry/docs/imgs",
    "../../../mola_state_estimation/docs/imgs",
    "../../../mp2p_icp/docs/source/imgs",
]


def copy_external_images(app):
    dst_dir = os.path.join(app.srcdir, "imgs")
    names = []
    for rel in EXTERNAL_IMAGE_DIRS:
        src_dir = os.path.normpath(os.path.join(app.srcdir, rel))
        if not os.path.isdir(src_dir):
            continue
        for name in sorted(os.listdir(src_dir)):
            src = os.path.join(src_dir, name)
            dst = os.path.join(dst_dir, name)
            if not os.path.isfile(src):
                continue
            names.append(name)
            if os.path.exists(dst) and not filecmp.cmp(src, dst, shallow=False):
                print(f"[conf.py] not overwriting different local image: {dst}")
                continue
            shutil.copy2(src, dst)
    # Keep the copies out of git (a .gitignore does not affect tracked files):
    with io.open(os.path.join(dst_dir, ".gitignore"), "w", encoding="utf-8") as f:
        f.write("# Generated by conf.py: images copied from other repositories.\n")
        f.write(".gitignore\n")
        f.writelines(n + "\n" for n in names)


# -- Furo: the right sidebar already lists the sections of each page, so the
# in-page ".. contents::" tables (kept in the sources, also included from other
# repositories) are dropped instead of being rendered twice.
def _drop_local_toc(app, doctree):
    from docutils import nodes
    for node in list(doctree.findall(nodes.topic)):
        if "contents" in node.get("classes", []):
            node.parent.remove(node)


def _home_page_url(app, pagename, templatename, context, doctree):
    """One URL for the home page: the site root, not ".../index.html", in its
    canonical link and in the sitemap (og:url is set in index.rst)."""
    if pagename == 'index':
        context['pageurl'] = app.config.html_baseurl
        app.sitemap_links.put('')


def setup(app):
    app.connect("builder-inited", build_tab_friendly_changelogs)
    app.connect("builder-inited", copy_external_images)
    app.connect("doctree-read", _drop_local_toc)
    app.connect("html-page-context", _home_page_url)
