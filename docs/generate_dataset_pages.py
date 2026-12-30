#!/usr/bin/env python3
"""Generate one documentation page per supported public dataset.

Everything MOLA knows about a public dataset lives in one shell file,
``mola_lidar_odometry/scripts/lib/profiles/<name>.sh``: where the data sits on
disk, which topics and frames it uses, which pipeline it wants and, in the
comments, *why*. That knowledge was invisible on the website, so the answer to
"how do I run MOLA on KITTI" was to read shell scripts.

This script turns those profiles, plus the wrapper scripts that call them, into
``.rst`` pages. It is run from the docs Makefile before sphinx-build; the output
is not committed, so a profile edit reaches the website with nothing to keep in
sync by hand.

The profile contract it relies on is documented in ``lib/dataset-profile.sh``:

  - a header comment block, before the first function: what the dataset is
  - ``mola_lo_profile_usage()``: the dataset-specific usage message
  - ``mola_lo_profile_resolve()``: ``: "${VAR:=default}"`` publications and calls
    to the ``mola_lo_use_*`` helpers, each explained by the comment right above
    it (with no blank line in between), plus ``MOLA_LO_LAUNCH_FILE`` and
    ``MOLA_LO_CLI_INPUT``

Comment lines starting with ``##`` are for maintainers and are not published.

Usage: generate_dataset_pages.py <profiles-dir> <scripts-dir> <output-dir>
"""

import itertools
import os
import re
import sys
import textwrap

# Optional "Published results" section of a dataset page: <name>.rst.inc here.
RESULTS_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "source", "dataset-results"
)

GITHUB_PROFILE_URL = (
    "https://github.com/MOLAorg/mola_lidar_odometry/blob/develop/"
    "scripts/lib/profiles/{name}.sh"
)

# The pipeline the wrappers run when neither the profile nor the user picks one.
DEFAULT_PIPELINE = "lidar3d-default.yaml"

# Datasets whose profile name is not a good title.
TITLE_OVERRIDES = {
    "kitti": "KITTI odometry benchmark",
    "kitti-raw": "KITTI raw recordings",
    "kitti360": "KITTI-360",
    "mulran": "MulRan",
    "newer-college": "Newer College",
    "oxford-spires": "Oxford Spires",
    "paris-luco": "Paris-Luco",
    "botanicgarden": "BotanicGarden",
    "citrusfarm": "CitrusFarm",
    "conslam": "ConSLAM",
    "geode": "GEODE",
    "grandtour": "GrandTour",
    "hilti2022": "Hilti 2022",
    "tiers": "TIERS",
    "rawlog": "MRPT rawlog files",
    "rosbag1": "ROS 1 bags",
    "rosbag2": "ROS 2 bags",
    "ouster": "Ouster sensors (live)",
    "fomo": "FoMo",
    "mcd": "MCD (Multi-Campus Dataset)",
    "ntu-viral": "NTU-VIRAL",
    "odyssey": "Odyssey",
    "vbr": "VBR",
}

# Datasets read in their original layout: the class whose documentation shows
# the expected directory tree.
READER_DOCS = {
    "kitti": ("mola::KittiOdometryDataset", "kitti_odometry_dataset"),
    "kitti360": ("mola::Kitti360Dataset", "kitti360_dataset"),
    "mulran": ("mola::MulranDataset", "mulran_dataset"),
    "paris-luco": ("mola::ParisLucoDataset", "paris_luco_dataset"),
}

# Remarks of the profile comments that mean nothing outside the computers of the
# developers: a paragraph is cut at the first sentence with one of these. New
# ones should go in "##" comment lines instead.
INTERNAL_REMARKS = re.compile(r"\blio/\w+\.md|server-side|on this machine")

# Conditions of the profiles on variables that the user does not set: what they
# mean, when true and when false.
LOCAL_VARIABLES = {
    "MOLA_LO_MODE gui": ("with the GUI launcher", "with the offline launcher"),
    "MOLA_LO_MODE cli": ("with the offline launcher", "with the GUI launcher"),
    "use_livox 1": ("with ``--livox``", "without ``--livox``"),
    "non_repetitive 1": ("with the Livox sensors", "with the other sensors"),
}


def dataset_title(name):
    """The page title of a profile: its override, else the name in title case."""
    return TITLE_OVERRIDES.get(name, name.replace("-", " ").title())


def strip_comment_block(lines):
    """Turn a run of '# ...' lines into plain text, keeping relative indent."""
    out = []
    for ln in lines:
        ln = ln.rstrip("\n")
        if ln.startswith("##"):
            continue
        if ln.strip() == "#":
            out.append("")
        elif ln.startswith("# "):
            out.append(ln[2:])
        elif ln.startswith("#"):
            out.append(ln[1:])
        else:
            out.append(ln)
    # drop leading/trailing blanks
    while out and not out[0].strip():
        out.pop(0)
    while out and not out[-1].strip():
        out.pop()
    return out


# ---------------------------------------------------------------------------
# Parsing of the shell files
# ---------------------------------------------------------------------------

# : "${VAR:=default}", maybe several per line. The default may hold one ${...}.
SETTING_RE = re.compile(
    r':\s*"\$\{([A-Za-z_]\w*):?=((?:[^{}"]|\{[^{}]*\})*)\}"'
)
FUNCTION_RE = re.compile(r"^(\w+)\s*\(\)\s*\{")
PIPELINE_RE = re.compile(
    r'^(MOLA_ODOMETRY_PIPELINE_YAML)="\$MOLA_LO_PIPELINES_DIR/([^"]+)"'
)
VARIABLE = r'"?\$\{?(\w+)(?::-[^}]*)?\}?"?'


def shell_functions(text):
    """Map each function of a shell file to (comment above it, body lines)."""
    functions = {}
    comment = []
    name = None
    for ln in text.split("\n"):
        if name is not None:
            if ln.startswith("}"):
                name = None
            else:
                functions[name][1].append(ln)
            continue
        m = FUNCTION_RE.match(ln)
        if m:
            name = m.group(1)
            functions[name] = (strip_comment_block(comment), [])
        comment = comment + [ln] if ln.startswith("#") else []
    return functions


def line_settings(line):
    """The (variable, default) pairs that one line of a profile publishes."""
    m = PIPELINE_RE.match(line)
    if m:
        return [m.groups()]
    if line.startswith("mola_lo_profile_settings "):
        return re.findall(r"(\w+)=(\S+)", line)
    return SETTING_RE.findall(line)


def describe_test(test):
    """(text, negated text) of a shell condition. None for the negation of a
    compound one."""
    parts = re.split(r"\s+&&\s+", test)
    if len(parts) > 1:
        return " and ".join(describe_test(p)[0] for p in parts), None
    m = re.match(rf"^\[+ {VARIABLE} (==?|!=|-eq) \"?([^\"]*?)\"? \]+$", test)
    if m:
        var, op, value = m.groups()
        texts = LOCAL_VARIABLES.get(
            f"{var} {value}",
            (f"if ``{var}`` is ``{value}``", f"if ``{var}`` is not ``{value}``"),
        )
        return texts if op != "!=" else texts[::-1]
    m = re.match(rf"^\[+ -([nz]) {VARIABLE} \]+$", test)
    if m:
        texts = (f"if ``{m.group(2)}`` is set", f"if ``{m.group(2)}`` is not set")
        return texts if m.group(1) == "n" else texts[::-1]
    m = re.match(rf"^\[+ -[fd] {VARIABLE} \]+$", test)
    if m:
        name = m.group(1).replace("_", " ")
        return f"if the {name} exists", f"if the {name} does not exist"
    return f"if ``{test}`` succeeds", f"if ``{test}`` fails"


class SettingsParser:
    """Collects what mola_lo_profile_resolve() publishes, in groups: the comment
    of a group and the settings right below it, each one with the shell
    conditions it is under."""

    def __init__(self, functions, library):
        self.functions = functions
        self.library = library
        self.groups = []
        self.launch_files = []
        self.cli_inputs = []

    def add(self, settings, conditions, comment, new_group):
        """Publish settings, in a new group or in the last one."""
        known = {(s, c) for g in self.groups for s, c in g["settings"]}
        settings = [
            (s, conditions)
            for s in settings
            if (s, conditions) not in known and (s, ()) not in known
        ]
        if not settings:
            return
        # Settings without a comment need no group of their own.
        if self.groups and not comment and not self.groups[-1]["comment"]:
            new_group = False
        if new_group or not self.groups:
            self.groups.append({"comment": comment, "settings": []})
        self.groups[-1]["settings"] += settings

    def walk(self, lines, outer=()):
        blocks = []  # the if/case statements we are in, outermost first
        comment = []  # the last comment, until a setting takes it
        comment_depth = 0  # number of blocks around it
        in_comment = False
        new_group = True

        # One statement per line: join the continuation lines.
        text = re.sub(r"\\\n\s*", " ", "\n".join(lines))
        text = re.sub(r"&&\n\s*", "&& ", text)

        for line in (ln.strip() for ln in text.split("\n")):
            if line.startswith("#"):
                if not in_comment:
                    comment = []
                comment.append(line)
                comment_depth = len(blocks)
                in_comment = True
                new_group = True
                continue
            in_comment = False
            if line.startswith("export "):
                continue

            # Conditions:
            m = re.match(r"^if (.*); then$", line)
            if m:
                blocks.append({"failed": [], "now": describe_test(m.group(1))})
                continue
            m = re.match(r"^elif (.*); then$|^else$", line)
            if m:
                block = blocks[-1]
                block["failed"].append(block["now"][1] or "otherwise")
                block["now"] = describe_test(m.group(1)) if m.group(1) else None
                if comment_depth >= len(blocks):
                    comment = []
                    new_group = True
                continue
            m = re.match(rf"^case {VARIABLE} in$", line)
            if m:
                blocks.append({"case": m.group(1), "now": None})
                continue
            if line in ("fi", "esac"):
                blocks.pop()
                if comment_depth > len(blocks):
                    comment = []
                    new_group = True
                continue
            end_of_arm = line.endswith(";;")
            if end_of_arm:
                line = line[:-2].strip()
            if blocks and "case" in blocks[-1] and blocks[-1]["now"] is None:
                m = re.match(r"^([^()]+)\)\s*(.*)$", line)
                if m:
                    var = blocks[-1]["case"]
                    values = [v.strip().strip('"') for v in m.group(1).split("|")]
                    if values == ["*"]:
                        now = f"if ``{var}`` has any other value"
                    else:
                        now = f"if ``{var}`` is " + " or ".join(f"``{v}``" for v in values)
                    blocks[-1]["now"] = (now, None)
                    line = m.group(2)
                    if comment_depth >= len(blocks):
                        comment = []
                        new_group = True
                    if not line and not end_of_arm:
                        continue

            conditions = outer
            for block in blocks:
                conditions += tuple(block.get("failed", []))
                if block["now"]:
                    conditions += (block["now"][0],)

            settings = line_settings(line)
            call = re.match(r"^(\w+)(?: \|\| return.*)?$", line)
            if settings:
                self.add(settings, conditions, strip_comment_block(comment), new_group)
                comment = []
                new_group = False
            elif call and call.group(1) in self.functions:
                self.walk(self.functions[call.group(1)][1], conditions)
                comment = []
                new_group = True
            elif call and call.group(1).startswith("mola_lo_use_"):
                about, body = self.library[call.group(1)]
                settings = [s for ln in body for s in line_settings(ln.strip())]
                about = [ln for block in paragraphs(about)[:1] for ln in block + [""]]
                self.add(settings, conditions, about + strip_comment_block(comment), True)
                comment = []
                new_group = True
            elif line.startswith("MOLA_LO_LAUNCH_FILE="):
                value = line.partition("=")[2]
                if value not in self.launch_files:
                    self.launch_files.append(value)
            elif line.startswith("MOLA_LO_CLI_INPUT=("):
                value = line.partition("=(")[2][:-1]
                if value not in self.cli_inputs:
                    self.cli_inputs.append(value)
            elif line or not end_of_arm:
                # Any other statement, or a blank line, ends comment and group.
                comment = []
                new_group = True
            if end_of_arm:
                blocks[-1]["now"] = None


def parse_usage(body):
    """Split a usage message into the argument lists it accepts ("Usage: $0
    ...", "$0 ...") and the rest of its lines."""
    lines = []
    for text in re.findall(r'^\s*echo\s+"((?:[^"\\]|\\.)*)"', "\n".join(body), re.M):
        # A line with a shell variable depends on the wrapper: skip it.
        if re.search(r"(?<!\\)\$\{", text):
            continue
        lines.append(text.replace('\\"', '"').replace("\\$", "$"))

    forms = []
    notes = []
    for ln in lines:
        m = re.match(r"^(?:Usage:)?\s*\$0\s*(.*)$", ln)
        # After other text, "$0 ..." is an example.
        if m and not notes:
            # A remark after the arguments becomes a shell comment.
            forms.append(re.sub(r"\s{2,}\((.*)\)$", r"  # \1", m.group(1).strip()))
        elif not ln.startswith("Error:"):
            notes.append(ln)
    return forms or [""], notes


def parse_profile(path, library):
    """Extract the documented parts of one profile file."""
    with open(path) as f:
        text = f.read()
    functions = shell_functions(text)

    # Header comment: the run of comment lines before the first function.
    header = re.split(r"^\w+\s*\(\)", text, maxsplit=1, flags=re.M)[0].split("\n")
    header = strip_comment_block(
        [ln for ln in header if ln.startswith("#") or not ln.strip()]
    )

    forms, notes = parse_usage(functions["mola_lo_profile_usage"][1])

    parser = SettingsParser(functions, library)
    parser.walk(functions["mola_lo_profile_resolve"][1])

    published = {v: d for g in parser.groups for (v, d), _ in g["settings"]}
    return {
        "header": header,
        "forms": forms,
        "notes": notes,
        "groups": parser.groups,
        "launch_files": parser.launch_files,
        "cli_inputs": parser.cli_inputs,
        "pipeline": published.get("MOLA_ODOMETRY_PIPELINE_YAML"),
        "smoother": "Smoother" in published.get("MOLA_STATE_ESTIMATOR", ""),
    }


def parse_wrappers(scripts_dir):
    """Map profile name -> list of (wrapper-name, mode)."""
    by_profile = {}
    for fn in sorted(os.listdir(scripts_dir)):
        path = os.path.join(scripts_dir, fn)
        if not fn.startswith("mola-lo-") or not os.path.isfile(path):
            continue
        with open(path) as f:
            text = f.read()
        m = re.search(r"mola_lo_load_profile\s+(\S+)", text)
        if not m:
            continue
        mode_m = re.search(r"MOLA_LO_MODE=(\w+)", text)
        mode = mode_m.group(1) if mode_m else "?"
        by_profile.setdefault(m.group(1), []).append((fn, mode))
    return by_profile


# ---------------------------------------------------------------------------
# Output
# ---------------------------------------------------------------------------


def rst_escape(text):
    """Neutralize inline markup in text lifted from shell comments.

    Shell comments are full of things reStructuredText reads as markup:
    ``base_*.bag`` is a glob to the author and an emphasis plus a hyperlink
    reference to docutils. A trailing underscore is the subtle one, because it
    turns any word into a reference to a target that does not exist.
    """
    # `code` in a comment is meant as a literal.
    pieces = re.split(r"`([^`]+)`", text)
    for i, piece in enumerate(pieces):
        if i % 2:
            pieces[i] = f"``{piece}``"
        else:
            piece = re.sub(r"\b(?:the|this) file(?:'s)? header\b", "the top of this page", piece)
            piece = re.sub(r"([*`|])", r"\\\1", piece)
            piece = re.sub(r"_(?=\W|$)", r"\\_", piece)
            pieces[i] = piece.replace(" -- ", " - ")
    return "".join(pieces)


def paragraphs(lines):
    """Split a text block into paragraphs, keeping indented runs verbatim."""
    blocks = []
    cur = []
    for ln in lines:
        if ln.strip():
            cur.append(ln)
        elif cur:
            blocks.append(cur)
            cur = []
    if cur:
        blocks.append(cur)
    return blocks


def join_lines(lines):
    """Unwrap a paragraph, up to its first internal remark, if any."""
    joined = ""
    for ln in lines:
        piece = ln.strip()
        # A comment wrapped after a hyphen is a real compound word
        # ("forward-velocity"), not a broken one: keep the hyphen and
        # do not insert a space.
        if joined.endswith("-") and not joined.endswith("--") and piece[:1].islower():
            joined += piece
        elif joined:
            joined += " " + piece
        else:
            joined = piece
    sentences = re.split(r"(?<=[.!?])\s+(?=[A-Z])", joined)
    public = itertools.takewhile(lambda s: not INTERNAL_REMARKS.search(s), sentences)
    return " ".join(public)


def split_layout(block):
    """Split a paragraph into runs of ("prose" | "item" | "literal", lines)."""
    runs = []
    for ln in block:
        indent = len(ln) - len(ln.lstrip())
        if re.match(r"^\s*-\s", ln):
            runs.append(("item", [re.sub(r"^\s*-\s+", "", ln)]))
            item_indent = indent
        elif runs and runs[-1][0] == "item" and indent > item_indent:
            runs[-1][1].append(ln)
        else:
            kind = "literal" if indent >= 2 else "prose"
            if runs and runs[-1][0] == kind:
                runs[-1][1].append(ln)
            else:
                runs.append((kind, [ln]))
    return runs


def emit_literal(lines, out):
    lines = textwrap.dedent("\n".join(lines)).split("\n")
    out += [".. code-block:: text", ""] + [("   " + ln).rstrip() for ln in lines] + [""]


def emit_text(lines, out):
    """Render comment prose: paragraphs, bullet lists and literal blocks."""
    runs = [run for block in paragraphs(lines) for run in split_layout(block)]
    for i, (kind, run) in enumerate(runs):
        if kind == "literal":
            emit_literal(run, out)
            continue
        text = join_lines(run)
        if not text:
            continue
        # A comment that ends with a colon introduces the shell line
        # below it, which is not shown here: end the sentence instead.
        if i == len(runs) - 1 and text.endswith(":"):
            text = text[:-1] + "."
        out.append(("- " if kind == "item" else "") + rst_escape(text))
        out.append("")


def first_paragraph(lines):
    """The first prose of a text block, as one line."""
    for block in paragraphs(lines):
        kind, run = split_layout(block)[0]
        if kind == "prose":
            return rst_escape(re.sub(r":$", ".", join_lines(run)))
    return ""


def emit_code(commands, out):
    out += [".. code-block:: bash", ""]
    out += [f"   {c}".rstrip() for c in commands]
    out.append("")


def show_default(default):
    """The default of a setting, as a table cell."""
    # An empty default is meaningful: the feature stays off unless
    # the variable is set. Rendering it as an empty literal is not.
    if not default.strip():
        return "empty: off unless you set it"
    # Computed in a local variable of the profile:
    if re.search(r"\$\{?[a-z]", default):
        return "chosen by the profile"
    return f"``{default}``"


def emit_table(header, rows, widths, out):
    out.append(".. list-table::")
    out.append(f"   :widths: {widths}")
    out.append(f"   :header-rows: {1 if header else 0}")
    out.append("")
    for row in ([header] if header else []) + rows:
        for i, cell in enumerate(row):
            out.append(("   * - " if i == 0 else "     - ") + cell)
    out.append("")


def emit_settings(groups, out):
    for group in groups:
        emit_text(group["comment"], out)
        header = ["Variable", "Default"]
        rows = [[f"``{var}``", show_default(d)] for (var, d), _ in group["settings"]]
        conditions = [c for _, c in group["settings"]]
        shared = os.path.commonprefix(conditions)
        if shared:
            out.append("Only " + ", and ".join(shared) + ":")
            out.append("")
        if any(c != shared for c in conditions):
            header.append("When")
            for row, c in zip(rows, conditions):
                row.append(", and ".join(c[len(shared):]) or "always")
        emit_table(header, rows, "50 50" if len(header) == 2 else "35 30 35", out)


def generate_page(name, prof, wrappers):
    title = dataset_title(name)
    out = []
    out.append(f".. _dataset_{name.replace('-', '_')}:")
    out.append("")
    out.append("=" * len(title))
    out.append(title)
    out.append("=" * len(title))
    out.append("")

    emit_text(prof["header"], out)

    # Results published for this dataset, written by hand: they are not
    # something a profile can know.
    if os.path.exists(os.path.join(RESULTS_DIR, f"{name}.rst.inc")):
        out.append("Published results")
        out.append("-----------------")
        out.append("")
        out.append(f".. include:: /dataset-results/{name}.rst.inc")
        out.append("")

    gui = [w for w, mode in wrappers if mode == "gui"]
    cli = [w for w, mode in wrappers if mode == "cli"]

    out.append("Running it")
    out.append("----------")
    out.append("")

    if gui:
        out.append("Online replay with the 3D GUI:")
        out.append("")
        emit_code([f"{w} {form}" for w in gui for form in prof["forms"]], out)

    if cli:
        out.append("Offline batch run:")
        out.append("")
        emit_code([f"{w} {form}" for w in cli for form in prof["forms"]], out)
        out.append(
            "The additional flags go to :ref:`mola-lidar-odometry-cli "
            "<mola_lidar_odometry_cli>`. To save the trajectory, add "
            "``--output-tum-path trajectory.tum``."
        )
        out.append("")

    # Offline replay needs an offline dataset source: the profiles without an
    # offline CLI wrapper read live sensors, which mola-cli rejects in that mode.
    if gui and cli:
        out.append(
            "With the 3D GUI, but processing every scan, in order, like the "
            "offline run (:ref:`offline replay <mola_cli_offline_replay>`, with "
            "MOLA and mola_lidar_odometry 3.9.0 or newer):"
        )
        out.append("")
        args = re.sub(r"\s*\[additional flags\].*$", "", prof["forms"][0])
        emit_code(
            [" ".join(x for x in (w, args, "--offline-replay") if x) for w in gui], out
        )

    if not gui and not cli:
        out.append("No wrapper script ships for this profile.")
        out.append("")

    # The rest of the usage message, but where the data is, which goes below.
    notes = "\n".join(prof["notes"])
    m = re.search(r"\s*(The dataset location is taken from \$\w+\.)", notes)
    if m:
        notes = notes.replace(m.group(0), "")
    notes = notes.strip("\n")
    if notes:
        out.append("Arguments and variables, from the usage message of the launchers:")
        out.append("")
        emit_literal(notes.replace("$0", (gui + cli + [name])[0]).split("\n"), out)

    if m:
        out.append("Where the data is read from")
        out.append("---------------------------")
        out.append("")
        text = rst_escape(m.group(1))
        if name in READER_DOCS:
            cls, label = READER_DOCS[name]
            text += (
                " The expected directory tree is in the documentation of "
                f":ref:`{cls} <doxid-classmola_1_1_{label}>`."
            )
        out.append(text)
        out.append("")

    if prof["groups"]:
        out.append("What this profile sets, and why")
        out.append("-------------------------------")
        out.append("")
        out.append(
            "These are defaults, not overrides: exporting any of these "
            "variables before running the wrapper takes precedence."
        )
        out.append("")
        emit_settings(prof["groups"], out)

    out.append("Under the hood")
    out.append("--------------")
    out.append("")
    rows = []
    if prof["launch_files"]:
        rows.append(
            ("Online launch file", " or ".join(f"``{f}``" for f in prof["launch_files"]))
        )
    if prof["cli_inputs"]:
        # The profile passes its own shell variables; show them as placeholders.
        inputs = [
            re.sub(r'"\$\{?(\w+)(?:\[\*\])?\}?"', r"<\1>", c).replace(
                "<MOLA_LO_BAGS_JOINED>", "<bags>"
            )
            for c in prof["cli_inputs"]
        ]
        rows.append(("Offline CLI input", " or ".join(f"``{c}``" for c in inputs)))
    pipeline = prof["pipeline"] or DEFAULT_PIPELINE
    note = "" if prof["pipeline"] else ", the default one"
    rows.append(
        ("Odometry pipeline", f"``{pipeline}``{note} (see :ref:`mola_lo_pipelines`)")
    )
    estimator = "the smoother" if prof["smoother"] else "the simple one, the default"
    rows.append(("State estimator", f"{estimator} (see :ref:`mola_sta_est_index`)"))
    rows.append(
        (
            "Profile source",
            f"`scripts/lib/profiles/{name}.sh "
            f"<{GITHUB_PROFILE_URL.format(name=name)}>`__",
        )
    )
    emit_table(None, rows, "30 70", out)

    return "\n".join(out) + "\n"


def launcher_names(wrappers):
    """The <name>s of the mola-lo-{gui,cli}-<name> launchers of a profile."""
    modes = {}
    for wrapper, mode in wrappers:
        modes.setdefault(re.sub(r"^mola-lo-(gui|cli)-", "", wrapper), set()).add(mode)
    names = []
    for name, has in modes.items():
        missing = {"gui": " (offline only)", "cli": " (GUI only)"}
        note = "".join(missing[m] for m in ("gui", "cli") if m not in has)
        names.append(f"``{name}``{note}")
    return ", ".join(names)


def generate_index(names, profs, wrappers):
    out = []
    out.append(".. _supported_datasets:")
    out.append("")
    title = "Running MOLA on a dataset"
    out.append("=" * len(title))
    out.append(title)
    out.append("=" * len(title))
    out.append("")
    out.append(
        "MOLA ships a wrapper script for each entry below, so running it takes "
        "one command and no configuration. Most are public benchmark datasets; "
        "the rest are the generic entry points for your own data, in a ROS 1 "
        "or ROS 2 bag, an MRPT rawlog, or straight off a live Ouster sensor. "
        "A few datasets ship neither bags nor files that MOLA reads: convert "
        "their recordings to a ROS 2 bag first, as their pages explain."
    )
    out.append("")
    out.append(
        "The launchers are ``mola-lo-gui-<launcher>`` (replay with the 3D GUI) and "
        "``mola-lo-cli-<launcher>`` (offline, as fast as the computer allows), with the "
        "names of the second column. To choose between both, see :ref:`gui_vs_cli`."
    )
    out.append("")
    out.append(
        "Each page is generated from that dataset's profile, which is also "
        "what the wrappers read, so what is written here is what actually runs."
    )
    out.append("")
    out.append(
        "For the underlying sensor and file-format support, see "
        ":ref:`supported_sensors`."
    )
    out.append("")
    rows = [
        [
            f":ref:`{dataset_title(n)} <dataset_{n.replace('-', '_')}>`",
            launcher_names(wrappers.get(n, [])),
            first_paragraph(profs[n]["header"]),
        ]
        for n in names
    ]
    emit_table(["Dataset", "Launcher", "What it is"], rows, "22 20 58", out)
    out.append(".. toctree::")
    out.append("   :maxdepth: 1")
    out.append("   :hidden:")
    out.append("")
    for n in names:
        out.append(f"   {n}")
    out.append("")
    return "\n".join(out) + "\n"


def main():
    if len(sys.argv) != 4:
        print(__doc__)
        return 2
    profiles_dir, scripts_dir, out_dir = sys.argv[1:4]

    if not os.path.isdir(profiles_dir):
        print(
            f"generate_dataset_pages: no profiles at {profiles_dir}. "
            "Is mola_lidar_odometry checked out next to mola?",
            file=sys.stderr,
        )
        return 1

    with open(os.path.join(profiles_dir, os.pardir, "dataset-profile.sh")) as f:
        library = shell_functions(f.read())
    wrappers = parse_wrappers(scripts_dir)
    os.makedirs(out_dir, exist_ok=True)

    names = sorted(
        f[:-3] for f in os.listdir(profiles_dir) if f.endswith(".sh")
    )
    profs = {}
    for name in names:
        prof = parse_profile(os.path.join(profiles_dir, f"{name}.sh"), library)
        profs[name] = prof
        page = generate_page(name, prof, wrappers.get(name, []))
        with open(os.path.join(out_dir, f"{name}.rst"), "w") as f:
            f.write(page)

    with open(os.path.join(out_dir, "index.rst"), "w") as f:
        f.write(generate_index(names, profs, wrappers))

    print(f"generate_dataset_pages: wrote {len(names)} dataset pages to {out_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
