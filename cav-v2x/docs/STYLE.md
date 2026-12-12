# Documentation standard

All thesis documentation follows IEEE editorial conventions, as set out in the *IEEE Editorial
Style Manual* and the *IEEE Reference Guide*. The formal documents are LaTeX sources built with the
`IEEEtran` class. Markdown files (this standard, the index, handoffs) are operational notes and
follow rules 3–9 below.

## 1. Documents and their class

| Document | Source | Class | Form |
|---|---|---|---|
| CAV V2X testbed: design, implementation and verification | `reports/cav-v2x-testbed.tex` | `\documentclass[journal]{IEEEtran}` | Technical report |
| AWSIM and Autoware platform issues | `reports/awsim-platform-issues.tex` | `\documentclass[journal]{IEEEtran}` | Technical note |
| Shared bibliography | `reports/references.bib` | BibTeX, `IEEEtran.bst` | — |

Build: `latexmk -pdf <file>.tex` in `docs/reports/` (or `tectonic <file>.tex`). Generated PDFs are not committed between milestones.

## 2. Structure

- **Front matter:** `\title`, `\author` with affiliation (Shiraz University of Technology, Shiraz, Iran), a `\thanks` footnote giving the supervisor, the revision date (ISO 8601) and the git commit the document describes.
- **Abstract:** a single paragraph of 250 words or fewer, with no citations and no undefined acronyms. It is followed by `IEEEkeywords` (Index Terms) in alphabetical order.
- **Sections** are numbered by the class (I, II, …; A, B, …; 1), 2), …). Technical report order:
  Introduction → Background and Related Work → System Architecture → Implementation →
  Verification and Results → Limitations and Future Work → Conclusion → Appendices → References.
- **Technical note, per issue:** *Symptom*, *Root Cause*, *Resolution* (or *Workaround*) and *Status*, as `\paragraph`-level run-in heads under one `\subsection` per issue. Issue numbers are kept stable (Issue 01–17) because other documents and commits cite them.

## 3. Voice and wording

- Formal, impersonal register. Use no contractions, colloquialisms, exclamations or rhetorical questions.
- Past tense for what was done or measured ("the ego was driven 615 m"). Present tense for what the system does ("`ego_app` publishes …") and for standing facts.
- Name things the same way every time; once a term is defined, it is not varied.
- Bold and italics are not used for emphasis in running text. Italics are for defined terms at first use and for variables.

## 4. Acronyms

Define each acronym at first use in the abstract and again at first use in the body, e.g.
"vehicle-to-everything (V2X)". Common ones: CAV, V2X, OBU, DDS, QoS, ROS 2, NPC, TTC, GNN, URP, SI. Units and well-known names (IEEE, GPU) are exempt.

## 5. Quantities, units, numbers

- SI units with `siunitx`: `\SI{2.5}{\metre\per\second\squared}`, `\SI{30}{\percent}`, `\num{50826}`.
  Put a space between number and unit and use the minus sign (−) for negative values.
- Variables are italic and multi-letter subscripts roman: $a_{\mathrm{max}}$, $t_{q1}$. Use the paper's symbols (Wang et al.) for its quantities.
- Every reported number states its conditions (scene, duration, attacker fraction, seed or bag) and is traceable to a bag, test run or commit. Anything not verified says so explicitly ("not reproduced", "inferred").
- Dates are ISO 8601 (2026-12-09).

## 6. Tables, figures, listings, equations

- Tables: caption **above**, numbered by the class (TABLE I), and cited in the text as "Table I" (`Table~\ref{tab:x}`). Use `booktabs` rules and no vertical lines. Wide tables use `table*`.
- Figures: caption **below**, cited as "Fig. 1" (`Fig.~\ref{fig:x}`). Images live in `docs/figures/`.
- Commands and code go in `listings` with a caption ("Listing 1"), monospaced. Inline identifiers, topics, files and parameters use `\texttt{}`.
- Equations are numbered when they are referenced, cited as "(3)", and punctuated as part of the sentence.

## 7. Citations and references

- IEEE numeric style: `\cite{key}` renders as [1]. References are numbered in order of first citation, via `\bibliographystyle{IEEEtran}` and `reports/references.bib`.
- Cite every external claim: papers, standards, datasets and software. Software and datasets are `@misc` with version, URL and access date.
- Before the thesis is submitted, check each entry against its DOI or publisher page; entries still marked `% verify` in the `.bib` have not been checked yet.

## 8. Reproducibility

Each verification result gives the command or tool that produced it (in a listing or an appendix), the software versions (AWSIM 2.0.1, Unity 6000.0.61f1, ROS 2 Humble) and the repository commit.

Every batch of recorded runs gets an entry in [EXPERIMENTS.md](EXPERIMENTS.md): batch ID, date, bags, configuration, exact command, code commit, validator command and result, and caveats. Runner scripts and configurations are committed in the repository (`tools/`, `src/cav_v2x/config/experiments/`), never kept only in a scratch folder. Negative and unexpected results are logged too.

## 9. Maintenance

- After each step, the testbed report gains or updates its Implementation and Verification subsections. Each platform problem becomes a numbered issue in the technical note.
- The documentation keeper session owns `docs/`; coding sessions report changes to it. Commits touching docs use `git commit --only -- <paths>`.
