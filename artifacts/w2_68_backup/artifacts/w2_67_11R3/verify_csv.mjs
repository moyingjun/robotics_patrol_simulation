// Independently import the delivered CSV into a workbook and reconcile its trial IDs.
import { readFileSync, writeFileSync } from "node:fs";
import { createRequire } from "node:module";
import { join, resolve } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

const root = fileURLToPath(new URL(".", import.meta.url));
const dependencies = resolve(process.argv[2], "..");
const localRequire = createRequire(import.meta.url);
const entry = localRequire.resolve("@oai/artifact-tool", { paths: [dependencies] });
const { Workbook } = await import(pathToFileURL(entry).href);
const structured = JSON.parse(readFileSync(join(root, "EXPERIMENT_METRICS.json"), "utf8"));
const text = readFileSync(join(root, "experiment_data.csv"), "utf8");
if (text.codePointAt(0) !== 0xfeff) throw new Error("Excel-compatible UTF-8 BOM missing");
const book = await Workbook.fromCSV(text.slice(1), { sheetName: "Experiments" });
const sheet = book.worksheets.getItem("Experiments");
const dimension = sheet.getUsedRange().values;
if (dimension.length !== structured.experiments.length + 1 || dimension[0][0] !== "experiment_id") {
  throw new Error("Imported row count or first header differs from the JSON record set");
}
for (const [index, pair] of structured.experiments.entries()) {
  if (dimension[index + 1][0] !== pair.experiment_id) throw new Error(`Imported trial ID differs at row ${index + 2}`);
}
const fields = dimension[0];
const numericIndex = fields.indexOf("actual_distance");
const slotIndex = fields.indexOf("target_bins");
for (const [index, trial] of structured.experiments.entries()) {
  const row = dimension[index + 1];
  if (trial.actual_distance != null && Math.abs(Number(row[numericIndex]) - trial.actual_distance) > 1e-8) {
    throw new Error(`Imported distance differs for ${trial.experiment_id}`);
  }
  if (trial.target_bins && JSON.stringify(JSON.parse(row[slotIndex])) !== JSON.stringify(trial.target_bins)) {
    throw new Error(`Imported target data differs for ${trial.experiment_id}`);
  }
}
const checked = { rows: structured.experiments.length, columns: fields.length, utf8_bom: true,
  imported_ids_match: true, measured_distances_match: true, nested_target_json_matches: true };
writeFileSync(join(root, "raw", "csv-workbook-import-check.json"), JSON.stringify(checked, null, 2) + "\n");
console.log(JSON.stringify(checked));
