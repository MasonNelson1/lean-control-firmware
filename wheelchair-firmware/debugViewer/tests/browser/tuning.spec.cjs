const {test, expect} = require('@playwright/test');
const mockSerial = require('./mock-serial.cjs');

// The Rider tuning page against the mocked HC-06: a change is sent only in
// DISARM, a lost reply is settled by reading the value back, the read-back and
// a Save follow, and the page says READY only after that.
test('rider tuning sends in DISARM only, survives a lost reply, reads back and saves', async ({page}) => {
  await mockSerial(page, {extraFields: [{id: 97, value: 0.2, max: 3}], loseSetReplies: 1});
  page.on('dialog', dialog => dialog.dismiss());
  await page.goto('./');
  await page.evaluate(() => localStorage.removeItem('lean-tuning-session'));
  await page.locator('#connection-connect').click();
  // Telemetry keeps coming, as the chair sends it at 20 Hz.
  await page.evaluate(() => { window.testMode = 'DISARM'; setInterval(() => serialTestMode(window.testMode), 200); });
  await page.locator('[data-page="tuning"]').click();
  await page.getByLabel('Step').selectOption({label: '5. Launch and stop in a straight line (97)'});
  const banner = page.locator('.tuning-ready');
  await expect(banner).toHaveText(/READY: 97 = 0\.2, read back/);
  await expect(banner).toHaveClass(/ready/);

  await page.getByLabel('Braking lean compensation (97)').fill('0.25');
  await page.getByRole('button', {name: 'Send to chair'}).click();
  // The first Set reply is lost: the page reads 97 back, finds 0.25 and stops there.
  await expect(banner).toHaveText(/READY: 97 = 0\.25, read back/, {timeout: 15000});
  expect(await page.evaluate(() => serialTestValue(97))).toBeCloseTo(0.25, 5);
  const commands = await page.evaluate(() => serialTestCommands);
  expect(commands.filter(c => c === 5).length).toBe(1);  // sent once: the read-back showed it landed
  expect(commands).toContain(6);                          // and saved
  await expect(page.locator('#tuning-log')).toContainText('reply lost');

  // Out of DISARM nothing is sent.
  await page.evaluate(() => { window.testMode = 'LEAN'; });
  await expect(page.getByRole('button', {name: 'Send to chair'})).toBeDisabled();
  const before = await page.evaluate(() => serialTestCommands.filter(c => c === 5).length);
  await page.evaluate(() => { window.testMode = 'DISARM'; });
  await expect(page.getByRole('button', {name: 'Send to chair'})).toBeEnabled();
  await page.evaluate(() => { window.testMode = 'LEAN'; });
  await expect(page.getByRole('button', {name: 'Send to chair'})).toBeDisabled();
  await page.getByLabel('Braking lean compensation (97)').fill('0.3');
  await page.getByRole('button', {name: 'Send to chair'}).click({force: true}).catch(() => {});
  expect(await page.evaluate(() => serialTestCommands.filter(c => c === 5).length)).toBe(before);
  expect(await page.evaluate(() => serialTestValue(97))).toBeCloseTo(0.25, 5);
});
