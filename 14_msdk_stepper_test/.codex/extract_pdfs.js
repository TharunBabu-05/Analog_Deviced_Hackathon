const fs = require("fs");
const path = require("path");
const { PDFParse } = require("pdf-parse");

const outDir = "pdf_text";
fs.mkdirSync(outDir, { recursive: true });

const files = fs.readdirSync(".").filter((file) => /\.pdf$/i.test(file));

(async () => {
  for (const file of files) {
    const parser = new PDFParse({ data: fs.readFileSync(file) });
    const data = await parser.getText();
    await parser.destroy();
    const safeName = file.replace(/[^a-zA-Z0-9_.-]/g, "_");
    const outPath = path.join(outDir, `${safeName}.txt`);
    fs.writeFileSync(outPath, data.text, "utf8");
    console.log(`${file} => ${data.total} pages, ${data.text.length} chars`);
  }
})().catch((error) => {
  console.error(error);
  process.exit(1);
});
