"""Build the Word and PDF report from final-report.md.

    py -3.12 buildReport.py [out folder]   (needs pandoc and Microsoft Word; close the report in Word first)

1. Takes final-report.md from section 1 on, adds a cover page and a table of
   contents, and fixes Markdown lists that pandoc would run into the text.
2. Converts it with pandoc.
3. Formats it in Word (formatReport.ps1): styles, tables, figure sizes, page
   numbers, the table of contents; saves Furuta-final-report.docx and .pdf.
"""
import os, re, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "final-report.md")
TMP_MD = os.path.join(HERE, "_build.md")
TMP_DOCX = os.path.join(HERE, f"_build{os.getpid()}.docx")
OUT_DIR = sys.argv[1] if len(sys.argv) > 1 else HERE   # optional: another output folder
OUT_DOCX = os.path.join(OUT_DIR, "Furuta-final-report.docx")
OUT_PDF = os.path.join(OUT_DIR, "Furuta-final-report.pdf")
PANDOC = os.path.expandvars(r"%LOCALAPPDATA%\Pandoc\pandoc.exe")
if not os.path.exists(PANDOC):
    PANDOC = "pandoc"

TEAM = [
    ("Bavly Maged Naguib Fahmy (team leader)", "2200385"),
    ("Ibrahim Ramadan ElDawy Fadl", "2200310"),
    ("Mohamed Hassan Mohamed Ali ElShall", "2200130"),
    ("Mokhtar Khalil Raafat Ibrahim", "2200552"),
    ("Omar Wessam Farouk Ali", "2200220"),
    ("Philopateer Hany Nashaat Henawy", "2200151"),
]

PAGE_BREAK = '```{=openxml}\n<w:p><w:r><w:br w:type="page"/></w:r></w:p>\n```\n'
TOC = ('```{=openxml}\n<w:p><w:r><w:fldChar w:fldCharType="begin" w:dirty="true"/></w:r>'
       '<w:r><w:instrText xml:space="preserve"> TOC \\o "2-3" \\h \\z \\u </w:instrText></w:r>'
       '<w:r><w:fldChar w:fldCharType="separate"/></w:r><w:r><w:t>Right-click to update the table of contents.</w:t></w:r>'
       '<w:r><w:fldChar w:fldCharType="end"/></w:r></w:p>\n```\n')


def div(style, text):
    return f'::: {{custom-style="{style}"}}\n{text}\n:::\n\n'


def cover():
    team = "| Team member | Student ID |\n|:---|:---:|\n" + "".join(f"| {n} | {i} |\n" for n, i in TEAM)
    return (
        div("Cover University", "Ain Shams University · Faculty of Engineering")
        + div("Cover Courses", "MCT411 Hybrid Control Systems · MCT413s Control Systems Design (2) · MCT414 Modern Control")
        + div("Cover Title", "FURUTA PENDULUM")
        + div("Cover Subtitle", "Modelling, Hybrid Control and Real-Time Dashboard")
        + div("Cover Kind", "FINAL TECHNICAL REPORT")
        + div("Cover Image", "![](figures/cover-rig.png)")
        + team + "\n"
        + div("Cover Link", "Repository: https://github.com/ELBOV21/furuta-pendulum-mct411")
        + PAGE_BREAK
        + div("Contents Title", "Contents")
        + TOC
    )


def body():
    text = open(SRC, encoding="utf-8").read()
    text = text[text.index("## 1. Introduction"):]
    out, fence, prev = [], False, ""
    for line in text.split("\n"):
        if line.startswith("```"):
            fence = not fence
        is_item = bool(re.match(r"^(\s*[-*] |\s*\d+\. )", line))
        prev_item = bool(re.match(r"^(\s*[-*] |\s*\d+\. )", prev))
        if not fence and is_item and prev.strip() and not prev_item and not prev.startswith("|"):
            out.append("")  # pandoc needs a blank line before a list
        out.append(line)
        prev = line
    return "\n".join(out)


def main():
    with open(TMP_MD, "w", encoding="utf-8") as f:
        f.write(cover() + "\n" + body())
    subprocess.run([PANDOC, TMP_MD, "-f", "markdown+raw_attribute", "-t", "docx",
                    "--resource-path=" + HERE, "-o", TMP_DOCX], check=True, cwd=HERE)
    subprocess.run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                    os.path.join(HERE, "formatReport.ps1"), TMP_DOCX, OUT_DOCX, OUT_PDF], check=True)
    for f in (TMP_MD, TMP_DOCX):
        try:
            os.remove(f)
        except OSError:
            pass
    print("written", OUT_DOCX, "and", OUT_PDF)


if __name__ == "__main__":
    sys.exit(main())
