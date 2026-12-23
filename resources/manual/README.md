# User manual files

The manual opened with F1 is read from this folder every time it opens, so a change shows after closing and opening it.

- `index.txt`: the tree. Two spaces per level, `> Title` is a group, any other line is a page (`dro/position` is the file
  `dro/position.txt`). The order is also the order of the Previous / Next buttons.
- `images/`: the screenshots (PNG, 8 bits per channel, not interlaced).

A page is a text file. An empty line ends a paragraph; a line without a mark continues the one above.

| Line | Meaning |
|---|---|
| `# Title` | Title of the page |
| `keywords: ...` | More words for the search, not shown |
| `image: name.png` | The screenshot, one per page, drawn at this place |
| `@ x,y,w,h \| left \| Title \| Text` | A label with a line to a part of the screenshot (pixels of the image). `left` or `right` is the side of the label |
| `@ x,y,w,h \| right top \| ...` | The line comes from above (`top`) or below (`bottom`) instead of the side, so it does not cross other parts. A number (`top 30`) sets how far away it runs |
| `@ x,y,w,h \| left dot \| ...` | No frame around the part, only the end of the line: for a part that a frame would cover, such as a colored border |
| `## Heading` | Heading |
| `- text` | Bullet |
| `+ text` | Numbered step |
| `= Term \| Description` | Row of a list of settings or keys |
| `note:` / `tip:` / `warning:` | Box |
| `see: id, id` | Buttons to related pages |

Screenshots are taken with the application at 1920 x 1080. Look at every label in the application: what it says must be
visible where its line ends, and the frame must not cover it or cut through letters.

In texts, `**bold**` (what is written on a button), `*name*` (a section or page) and `` `Key` `` are marked. Keep label texts to one or two short
sentences: details go into the lists.

`regression_tests` checks these files: missing pages and images, labels outside their screenshot, wrong lines. `regression_tests manual` runs only this check.
